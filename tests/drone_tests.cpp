// Tests of the drone simulation. Each result is compared with something computed another way.
// Prints a summary and saves it to results/tests_engine.txt, where tools/export_web_data.py reads it.
#include <chrono>
#include <cstdio>
#include <fstream>
#include <stdexcept>
#include <string>

#include "drone/simulation.hpp"

using namespace drone;

namespace {
void expect(bool condition, const std::string& message) {
  if (!condition) throw std::runtime_error(message);
}

Parameters calm() {
  Parameters p;
  p.mean_wind = p.gust = 0;
  return p;
}

void finish(Simulation& s, double limit = 60) {
  while (s.time() < limit && s.controller().phase() != Phase::kDone && !s.crashed()) s.step();
}

void tiltedRotorsPushEveryWay() {
  for (const double degrees : {5, 20, 32, 45}) {
    Parameters p;
    p.cant = radians(degrees);
    expect(rotorMap(p).fullPivLu().rank() == 6, "the tilted rotors cannot make every wrench");
  }
  expect(rotorMap(Parameters::quadrotor()).fullPivLu().rank() == 4, "the quadrotor should reach four directions");
}

void allocationBeatsRandomSearch() {
  const Parameters p;
  const RotorMap map = rotorMap(p);
  std::mt19937 random(2);
  std::uniform_real_distribution<double> uniform(-1, 1);
  const Vec6 weight = (Vec6() << 1.0, 0.6, 1.5, 12, 12, 6).finished();
  for (int k = 0; k < 300; ++k) {
    Wrench wanted;
    wanted << 15 * uniform(random), 15 * uniform(random), 30 + 30 * uniform(random), 2 * uniform(random), 2 * uniform(random), uniform(random);
    const Eigen::VectorXd chosen = allocate(p, map, wanted);
    expect(chosen.minCoeff() >= leastThrust(p) - 1e-9 && chosen.maxCoeff() <= mostThrust(p) + 1e-9, "a thrust is outside its limits");
    const auto miss = [&](const Eigen::VectorXd& thrust) { return weight.cwiseProduct(map * thrust - wanted).norm(); };
    for (int j = 0; j < 300; ++j) {
      Eigen::VectorXd other = chosen;
      for (int i = 0; i < p.rotors; ++i) other(i) = std::clamp(other(i) + (j % 3 ? 0.3 : 5) * uniform(random), leastThrust(p), mostThrust(p));
      expect(miss(other) > miss(chosen) - 2e-3, "a random allocation comes closer to the wrench");
    }
  }
}

void pushLimitIsWhereAllocationFails() {
  for (const double degrees : {15, 25, 32, 40}) {
    Parameters p;
    p.cant = radians(degrees);
    const RotorMap map = rotorMap(p);
    const double limit = pushLimit(p, 0, Vec3::UnitX());
    const auto missed = [&](double push) {
      Wrench wrench = Wrench::Zero();
      wrench.head<3>() = Vec3(push, 0, p.mass * kGravity);
      wrench.tail<3>() = p.tip.cross(Vec3(push, 0, 0));
      return (map * allocate(p, map, wrench) - wrench).norm();
    };
    expect(missed(0.99 * limit) < 0.02 && missed(1.05 * limit) > 0.05, "the limit is not where the rotors run out");
  }
}

void pressedProbeActsLikeItsSpring() {
  const Parameters p;
  ProbePad pad;
  const double depth = 0.001, series = 1 / (1 / p.probe_stiffness + 1 / p.wall_stiffness);
  const auto still = pad.step(p, Wall{}, Vec3(depth, 0, 0) - p.tip, Mat3::Identity(), Vec3::Zero(), Vec3::Zero(), 5e-4);
  expect(std::abs(still.normal - series * depth) < 1e-9, "the spring force is wrong");
  ContactForce sliding;
  for (int i = 0; i < 2000; ++i) sliding = pad.step(p, Wall{}, Vec3(depth, i * 5e-5, 0) - p.tip, Mat3::Identity(), Vec3(0, 0.1, 0), Vec3::Zero(), 5e-4);
  expect(std::abs(sliding.force.y() + p.friction * sliding.normal) < 1e-3, "sliding friction is not the friction share of the normal force");
}

void gustsHaveTheirSetStrength() {
  Parameters p;
  Wind wind(p, 3);
  Vec3 sum = Vec3::Zero(), squares = Vec3::Zero();
  constexpr int kSamples = 4000000;
  for (int i = 0; i < kSamples; ++i) {
    const Vec3 w = wind.step(0.01);
    sum += w, squares += w.cwiseAbs2();
  }
  const Vec3 mean = sum / kSamples, spread = (squares / kSamples - mean.cwiseAbs2()).cwiseSqrt();
  expect(std::abs(mean.norm() - p.mean_wind) < 0.2, "the mean wind is off");
  expect((spread.array() / p.gust - 1).abs().maxCoeff() < 0.12, "a gust component has the wrong strength");
}

void estimatorErrorsMatchTheirSize() {
  double worst = 0, position = 0, turn = 0;
  long samples = 0;
  for (unsigned seed = 1; seed <= 10; ++seed) {
    Simulation s(Parameters{}, Wall{}, seed);
    s.start({0.5, 0.2});
    while (s.time() < 8) {
      s.step();
      if (s.time() < 2) continue;
      const double off = (s.estimator().motion().position - s.motion().position).norm();
      worst = std::max(worst, off), position += off * off, turn += turnBetween(s.motion().attitude, s.estimator().motion().attitude).squaredNorm(), ++samples;
    }
  }
  expect(std::sqrt(position / double(samples)) < 0.01, "the position estimate is worse than a single fix");
  expect(std::sqrt(turn / double(samples)) < radians(0.5) && worst < 0.03, "the estimate strays");
}

void itHoversPitchedWithoutDrifting() {
  const Wall leaning{radians(10), 0};
  Parameters p = calm();
  p.standoff = 0.4;
  p.approach_speed = 0;  // stays at the standoff
  Simulation s(p, leaning, 4, 1.6 * leaning.normal(Vec3::Zero()));
  s.start({});
  while (s.time() < 6) s.step();
  const Vec3 before = s.motion().position;
  double drift = 0;
  while (s.time() < 12) s.step(), drift = std::max(drift, (s.motion().position - before).norm());
  const double pitch = std::asin(s.motion().attitude(2, 0));
  expect(std::abs(pitch - radians(10)) < radians(1), "the body is not square to the wall");
  expect(drift < 0.03, "it drifts while pitched");
}

void theControllerOnlyKnowsItsSensor() {
  Parameters p = calm();
  p.force_noise = 0;
  double off = 0;
  Simulation honest(p, Wall{}, 12);
  p.force_bias = 0;
  Simulation unbiased(p, Wall{}, 12);
  for (Simulation* s : {&honest, &unbiased}) {
    s->start({});
    while (!s->controller().hasReading() && s->time() < 30) s->step();
    off = std::abs(s->truth().force - s->measuredForce());
    expect(std::abs(s->measuredForce() - s->controller().commandedForce()) < 0.5, "the measured force is not regulated");
  }
  expect(off < 0.15, "without a bias the sensor should agree with the wall");
}

void aShoveOffTheWallDoesNotWindUp() {
  for (unsigned seed = 1; seed <= 8; ++seed) {
    Simulation s(calm(), Wall{}, seed);
    s.start({});
    while (s.controller().phase() != Phase::kPress && s.time() < 30) s.step();
    for (int i = 0; i < 300; ++i) s.step();
    s.shove(Vec3(-25, 0, 0), 0.2);
    finish(s);
    expect(s.controller().contactsLost() > 0, "the shove was too weak to test anything");
    expect(s.truth().reading, "it did not get its reading after the shove");
    expect(s.truth().peak < 12, "it hit the wall hard when it came back");
  }
}

void itFindsAPipesDirection() {
  const Wall pipe{0, 0.5};
  for (const double around : {-0.08, 0.0, 0.08}) {
    Simulation s(calm(), pipe, 6, 1.6 * pipe.normal(Vec3::Zero()));
    s.start({0, around});
    while (s.controller().phase() != Phase::kPress && s.time() < 30) s.step();
    for (int i = 0; i < 400; ++i) s.step();
    const Vec3 tip = s.motion().position + s.motion().attitude * s.parameters().tip;
    expect(std::acos(s.controller().wallNormal().dot(pipe.normal(tip))) < radians(3), "the estimated direction is off by more than 3 degrees");
  }
}

void theSameSeedGivesTheSameFlight() {
  Simulation a(Parameters{}, Wall{}, 21), b(Parameters{}, Wall{}, 21), c(Parameters{}, Wall{}, 22);
  for (Simulation* s : {&a, &b, &c}) s->start({}), finish(*s, 10);
  expect(a.motion().position == b.motion().position, "two flights with one seed differ");
  expect(a.motion().position != c.motion().position, "the seed changes nothing");
}

void aWeakDroneIsReportedAsCrashed() {
  Parameters p = calm();
  p.thrust_error = -0.75;
  Simulation s(p, Wall{}, 1);
  s.start({});
  finish(s);
  expect(s.crashed() && !s.truth().reading, "a drone that cannot fly was not reported");
}
}  // namespace

int main() {
  const std::pair<const char*, void (*)()> tests[] = {
      {"tiltedRotorsPushEveryWay", tiltedRotorsPushEveryWay}, {"allocationBeatsRandomSearch", allocationBeatsRandomSearch}, {"pushLimitIsWhereAllocationFails", pushLimitIsWhereAllocationFails},
      {"pressedProbeActsLikeItsSpring", pressedProbeActsLikeItsSpring}, {"gustsHaveTheirSetStrength", gustsHaveTheirSetStrength}, {"estimatorErrorsMatchTheirSize", estimatorErrorsMatchTheirSize},
      {"itHoversPitchedWithoutDrifting", itHoversPitchedWithoutDrifting}, {"theControllerOnlyKnowsItsSensor", theControllerOnlyKnowsItsSensor}, {"aShoveOffTheWallDoesNotWindUp", aShoveOffTheWallDoesNotWindUp},
      {"itFindsAPipesDirection", itFindsAPipesDirection}, {"theSameSeedGivesTheSameFlight", theSameSeedGivesTheSameFlight}, {"aWeakDroneIsReportedAsCrashed", aWeakDroneIsReportedAsCrashed}};
  std::ofstream summary("results/tests_engine.txt");
  int passed = 0;
  for (const auto& [name, test] : tests) {
    const auto began = std::chrono::steady_clock::now();
    std::string message;
    try {
      test();
    } catch (const std::exception& caught) {
      message = caught.what();
    }
    passed += message.empty();
    char line[400];
    std::snprintf(line, sizeof line, "%-40s %s  (%.1f s) %s", name, message.empty() ? "PASS" : "FAIL", std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count(), message.c_str());
    std::printf("%s\n", line);
    summary << line << '\n';
  }
  std::printf("%d of %zu tests passed\n", passed, std::size(tests));
  return passed != int(std::size(tests));
}
