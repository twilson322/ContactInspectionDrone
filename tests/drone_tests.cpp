// Tests of the drone simulation. Each result is compared with something computed another way.
// Prints a summary and saves it to results/tests_engine.txt, where tools/export_web_data.py reads
// it.
#include <chrono>
#include <cstdio>
#include <fstream>
#include <stdexcept>
#include <string>

#include "drone/simulation.hpp"

using namespace drone;

namespace {
void expect(bool condition, const std::string& message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

Parameters calm() {
  Parameters parameters;
  parameters.mean_wind = parameters.gust = 0;
  return parameters;
}

void finish(Simulation& simulation, double limit = 60) {
  while (simulation.time() < limit && simulation.controller().phase() != Phase::kDone &&
         !simulation.crashed()) {
    simulation.step();
  }
}

void tiltedRotorsPushEveryWay() {
  for (const double degrees : {5, 20, 32, 45}) {
    Parameters parameters;
    parameters.cant = radians(degrees);
    expect(rotorMap(parameters).fullPivLu().rank() == 6,
           "the tilted rotors cannot make every wrench");
  }
  expect(rotorMap(Parameters::quadrotor()).fullPivLu().rank() == 4,
         "the quadrotor should reach four directions");
}

void allocationBeatsRandomSearch() {
  const Parameters parameters;
  const RotorMap map = rotorMap(parameters);
  std::mt19937 random(2);
  std::uniform_real_distribution<double> uniform(-1, 1);
  const Vec6 weight = (Vec6() << 1.0, 0.6, 1.5, 12, 12, 6).finished();
  for (int k = 0; k < 300; ++k) {
    Wrench wanted;
    wanted << 15 * uniform(random), 15 * uniform(random), 30 + 30 * uniform(random),
        2 * uniform(random), 2 * uniform(random), uniform(random);
    const Eigen::VectorXd chosen = allocate(parameters, map, wanted);
    expect(chosen.minCoeff() >= leastThrust(parameters) - 1e-9 &&
               chosen.maxCoeff() <= mostThrust(parameters) + 1e-9,
           "a thrust is outside its limits");
    const auto miss = [&](const Eigen::VectorXd& thrust) {
      return weight.cwiseProduct(map * thrust - wanted).norm();
    };
    for (int j = 0; j < 300; ++j) {
      Eigen::VectorXd other = chosen;
      for (int i = 0; i < parameters.rotors; ++i) {
        other(i) = std::clamp(other(i) + (j % 3 ? 0.3 : 5) * uniform(random),
                              leastThrust(parameters), mostThrust(parameters));
      }
      expect(miss(other) > miss(chosen) - 2e-3, "a random allocation comes closer to the wrench");
    }
  }
}

void pushLimitIsWhereAllocationFails() {
  for (const double degrees : {15, 25, 32, 40}) {
    Parameters parameters;
    parameters.cant = radians(degrees);
    const RotorMap map = rotorMap(parameters);
    const double limit = pushLimit(parameters, 0, Vec3::UnitX());
    const auto missed = [&](double push) {
      Wrench wrench = Wrench::Zero();
      wrench.head<3>() = Vec3(push, 0, parameters.mass * kGravity);
      wrench.tail<3>() = parameters.tip.cross(Vec3(push, 0, 0));
      return (map * allocate(parameters, map, wrench) - wrench).norm();
    };
    expect(missed(0.99 * limit) < 0.02 && missed(1.05 * limit) > 0.05,
           "the limit is not where the rotors run out");
  }
}

void pressedProbeActsLikeItsSpring() {
  const Parameters parameters;
  const auto pressed = [&](double depth) {
    ProbePad pad;
    ContactForce contact;
    for (int i = 0; i < 4000; ++i) {
      contact = pad.step(parameters, Wall{}, Vec3(depth, 0, 0) - parameters.tip, Mat3::Identity(),
                         Vec3::Zero(), Vec3::Zero(), 5e-4);
    }
    return contact;
  };
  // Below the preload only the rubber gives way. Above it, rubber and spring share the depth.
  const double light = 0.8 * parameters.preload / parameters.pad_stiffness;
  expect(std::abs(pressed(light).normal - 0.8 * parameters.preload) < 1e-6 &&
             pressed(light).slide < 1e-9,
         "a light push should not move the nose");
  const double depth = 0.001;
  const double wanted = (depth + parameters.preload / parameters.probe_stiffness) /
                        (1 / parameters.pad_stiffness + 1 / parameters.probe_stiffness);
  expect(std::abs(pressed(depth).normal - wanted) < 1e-3, "the spring force is wrong");
  expect(pressed(0.009).slide > parameters.travel - 1e-6 && pressed(0.009).normal > 100,
         "the nose should reach its end stop");
  ProbePad pad;
  ContactForce sliding;
  for (int i = 0; i < 2000; ++i) {
    sliding = pad.step(parameters, Wall{}, Vec3(depth, i * 5e-5, 0) - parameters.tip,
                       Mat3::Identity(), Vec3(0, 0.1, 0), Vec3::Zero(), 5e-4);
  }
  expect(std::abs(sliding.force.y() + parameters.friction * sliding.normal) < 1e-3,
         "sliding friction is not the friction share of the normal force");
}

void motorPowerMatchesTheMakersTable() {
  // Grams of thrust and watts of the SunnySky X2216 at 14.8 V with a 9 x 4.5 inch propeller.
  for (const auto& [grams, watts] :
       {std::pair{300, 38.5}, {500, 74.0}, {700, 121.4}, {1000, 207.2}, {1300, 296.0}}) {
    expect(std::abs(motorPower(grams / 1000.0 * kGravity) / watts - 1) < 0.06,
           "the motor's power is off");
  }
}

void gustsHaveTheirSetStrength() {
  Parameters parameters;
  Wind wind(parameters, 3);
  Vec3 sum = Vec3::Zero();
  Vec3 squares = Vec3::Zero();
  constexpr int kSamples = 4000000;
  for (int i = 0; i < kSamples; ++i) {
    const Vec3 w = wind.step(0.01);
    sum += w;
    squares += w.cwiseAbs2();
  }
  const Vec3 mean = sum / kSamples;
  const Vec3 spread = (squares / kSamples - mean.cwiseAbs2()).cwiseSqrt();
  expect(std::abs(mean.norm() - parameters.mean_wind) < 0.2, "the mean wind is off");
  expect((spread.array() / parameters.gust - 1).abs().maxCoeff() < 0.12,
         "a gust component has the wrong strength");
}

void estimatorErrorsMatchTheirSize() {
  double worst = 0;
  double position = 0;
  double turn = 0;
  long samples = 0;
  for (unsigned seed = 1; seed <= 10; ++seed) {
    Simulation simulation(Parameters{}, Wall{}, seed);
    simulation.start({0.5, 0.2});
    while (simulation.time() < 8) {
      simulation.step();
      if (simulation.time() < 2) {
        continue;
      }
      const double off =
          (simulation.estimator().motion().position - simulation.motion().position).norm();
      worst = std::max(worst, off);
      position += off * off;
      turn += turnBetween(simulation.motion().attitude, simulation.estimator().motion().attitude)
                  .squaredNorm();
      ++samples;
    }
  }
  expect(std::sqrt(position / double(samples)) < 0.01,
         "the position estimate is worse than a single fix");
  expect(std::sqrt(turn / double(samples)) < radians(0.5) && worst < 0.03, "the estimate strays");
}

void itHoversPitchedWithoutDrifting() {
  const Wall leaning{radians(10), 0};
  Parameters parameters = calm();
  parameters.standoff = 0.4;
  parameters.approach_speed = 0;  // stays at the standoff
  Simulation simulation(parameters, leaning, 4, 1.6 * leaning.normal(Vec3::Zero()));
  simulation.start({});
  while (simulation.time() < 6) {
    simulation.step();
  }
  const Vec3 before = simulation.motion().position;
  double drift = 0;
  while (simulation.time() < 12) {
    simulation.step();
    drift = std::max(drift, (simulation.motion().position - before).norm());
  }
  const double pitch = std::asin(simulation.motion().attitude(2, 0));
  expect(std::abs(pitch - radians(10)) < radians(1), "the body is not square to the wall");
  expect(drift < 0.03, "it drifts while pitched");
}

void theControllerOnlyKnowsItsSensor() {
  Parameters parameters = calm();
  parameters.force_noise = 0;
  double off = 0;
  Simulation honest(parameters, Wall{}, 12);
  parameters.force_bias = 0;
  Simulation unbiased(parameters, Wall{}, 12);
  for (Simulation* simulation : {&honest, &unbiased}) {
    simulation->start({});
    while (!simulation->controller().hasReading() && simulation->time() < 30) {
      simulation->step();
    }
    off = std::abs(simulation->truth().force - simulation->measuredForce());
    expect(std::abs(simulation->measuredForce() - simulation->controller().commandedForce()) < 0.5,
           "the measured force is not regulated");
  }
  expect(off < 0.15, "without a bias the sensor should agree with the wall");
}

void aShoveOffTheWallDoesNotWindUp() {
  for (unsigned seed = 1; seed <= 8; ++seed) {
    Simulation simulation(calm(), Wall{}, seed);
    simulation.start({});
    while (simulation.controller().phase() != Phase::kPress && simulation.time() < 30) {
      simulation.step();
    }
    for (int i = 0; i < 300; ++i) {
      simulation.step();
    }
    simulation.shove(Vec3(-25, 0, 0), 0.2);
    finish(simulation);
    expect(simulation.controller().contactsLost() > 0, "the shove was too weak to test anything");
    expect(simulation.truth().reading, "it did not get its reading after the shove");
    expect(simulation.truth().peak < 12, "it hit the wall hard when it came back");
  }
}

void itFindsAPipesDirection() {
  const Wall pipe{0, 0.5};
  for (const double around : {-0.08, 0.0, 0.08}) {
    Parameters parameters = calm();
    parameters.range_bias = 0;
    Simulation simulation(parameters, pipe, 6, 1.6 * pipe.normal(Vec3::Zero()));
    simulation.start({0, around});
    while (simulation.controller().phase() != Phase::kPress && simulation.time() < 30) {
      simulation.step();
    }
    for (int i = 0; i < 400; ++i) {
      simulation.step();
    }
    const Vec3 tip =
        simulation.motion().position + simulation.motion().attitude * simulation.parameters().tip;
    expect(std::acos(simulation.controller().wallNormal().dot(pipe.normal(tip))) < radians(3),
           "the estimated direction is off by more than 3 degrees");
  }
}

void theSameSeedGivesTheSameFlight() {
  Simulation a(Parameters{}, Wall{}, 21);
  Simulation b(Parameters{}, Wall{}, 21);
  Simulation c(Parameters{}, Wall{}, 22);
  for (Simulation* simulation : {&a, &b, &c}) {
    simulation->start({});
    finish(*simulation, 10);
  }
  expect(a.motion().position == b.motion().position, "two flights with one seed differ");
  expect(a.motion().position != c.motion().position, "the seed changes nothing");
}

void aWeakDroneIsReportedAsCrashed() {
  Parameters parameters = calm();
  parameters.thrust_error = -0.75;
  Simulation simulation(parameters, Wall{}, 1);
  simulation.start({});
  finish(simulation);
  expect(simulation.crashed() && !simulation.truth().reading,
         "a drone that cannot fly was not reported");
}
}  // namespace

int main() {
  const std::pair<const char*, void (*)()> tests[] = {
      {"tiltedRotorsPushEveryWay", tiltedRotorsPushEveryWay},
      {"allocationBeatsRandomSearch", allocationBeatsRandomSearch},
      {"pushLimitIsWhereAllocationFails", pushLimitIsWhereAllocationFails},
      {"pressedProbeActsLikeItsSpring", pressedProbeActsLikeItsSpring},
      {"motorPowerMatchesTheMakersTable", motorPowerMatchesTheMakersTable},
      {"gustsHaveTheirSetStrength", gustsHaveTheirSetStrength},
      {"estimatorErrorsMatchTheirSize", estimatorErrorsMatchTheirSize},
      {"itHoversPitchedWithoutDrifting", itHoversPitchedWithoutDrifting},
      {"theControllerOnlyKnowsItsSensor", theControllerOnlyKnowsItsSensor},
      {"aShoveOffTheWallDoesNotWindUp", aShoveOffTheWallDoesNotWindUp},
      {"itFindsAPipesDirection", itFindsAPipesDirection},
      {"theSameSeedGivesTheSameFlight", theSameSeedGivesTheSameFlight},
      {"aWeakDroneIsReportedAsCrashed", aWeakDroneIsReportedAsCrashed}};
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
    std::snprintf(line, sizeof line, "%-40s %s  (%.1f s) %s", name,
                  message.empty() ? "PASS" : "FAIL",
                  std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count(),
                  message.c_str());
    std::printf("%s\n", line);
    summary << line << '\n';
  }
  std::printf("%d of %zu tests passed\n", passed, std::size(tests));
  return passed != int(std::size(tests));
}
