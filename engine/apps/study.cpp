// Runs the published studies and writes results/<name>.json. Usage: study [name]
#include <algorithm>
#include <atomic>
#include <cstdio>
#include <fstream>
#include <functional>
#include <numeric>
#include <sstream>
#include <string>
#include <thread>

#include "drone/simulation.hpp"

using namespace drone;

namespace {
constexpr double kGustShare = 0.3;                        // gust standard deviation over mean wind
constexpr double kSmoothing = 0.1, kBatteryVolts = 14.8;  // s, V

void inParallel(int count, const std::function<void(int)>& job) {
  std::atomic<int> next{0};
  const auto work = [&] {
    for (int i; (i = next++) < count;) {
      job(i);
    }
  };
  std::vector<std::thread> threads;
  for (unsigned i = 1; i < std::max(1u, std::thread::hardware_concurrency()); ++i) {
    threads.emplace_back(work);
  }
  work();
  for (auto& thread : threads) {
    thread.join();
  }
}

std::string list(const std::vector<std::string>& rows) {
  std::string out = "[\n";
  for (size_t i = 0; i < rows.size(); ++i) {
    out += "  " + rows[i] + (i + 1 < rows.size() ? ",\n" : "\n");
  }
  return out + "]\n";
}

template <typename Values>
std::string list(const Values& values) {
  std::ostringstream out;
  out << "[";
  for (size_t i = 0; i < size_t(values.size()); ++i) {
    out << (i ? ", " : "") << values[Eigen::Index(i)];
  }
  out << "]";
  return out.str();
}

Parameters inWind(Parameters parameters, double mean) {
  parameters.mean_wind = mean;
  parameters.gust = kGustShare * mean;
  return parameters;
}

struct Outcome {
  bool reading = false, crashed = false, slid = false;
  double power = 0, current = 0;  // W on average, and A in the hardest tenth of a second
  double seconds = 0, peak = 0, steadiest = 0, force_error = 0, slide_error = 0, tilt = 0;
  int lost = 0;
};

Outcome fly(const Parameters& parameters, const Wall& wall, const Task& task, unsigned seed,
            double most_seconds = 60) {
  Simulation simulation(parameters, wall, seed,
                        wall.surface(0, 0) + 1.6 * wall.normal(wall.surface(0, 0)));
  simulation.start(task);
  Outcome out;
  double squares = 0;
  double tilt = 0;
  long samples = 0;
  double watts = 0;
  double recent = 0;
  long steps = 0;
  while (simulation.time() < most_seconds && simulation.controller().phase() != Phase::kDone &&
         !simulation.crashed()) {
    simulation.step();
    double now = 0;
    for (const double speed : simulation.rotorSpeed()) {
      now += motorPower(parameters.thrust_coefficient * speed * speed);
    }
    watts += now;
    ++steps;
    recent += (now - recent) / (kSmoothing * parameters.control_rate);
    out.current = std::max(out.current, recent / kBatteryVolts);
    out.steadiest = std::max(out.steadiest, simulation.truth().window);
    if (simulation.controller().phase() == Phase::kPress &&
        simulation.controller().commandedForce() >= parameters.force) {
      squares += std::pow(simulation.truth().force - parameters.force, 2);
      tilt = std::max(tilt, simulation.truth().tilt);
      ++samples;
    }
  }
  out.power = watts / double(steps);
  out.reading = simulation.truth().reading;
  out.crashed = simulation.crashed();
  out.slid = out.reading && !out.crashed && simulation.controller().contactsLost() == 0 &&
             simulation.controller().phase() == Phase::kDone;
  out.seconds = simulation.time();
  out.peak = simulation.truth().peak;
  out.force_error = samples ? std::sqrt(squares / double(samples)) : 0;
  out.tilt = tilt * 180 / kPi;
  out.slide_error = simulation.truth().slide_error;
  out.lost = simulation.controller().contactsLost();
  return out;
}

struct Summary {
  double readings = 0, crashes = 0, slid = 0, seconds = 0, peak = 0, worst_peak = 0,
         force_error = 0, slide_error = 0, tilt = 0, power = 0, current = 0;
};

Summary flyMany(const Parameters& parameters, const Wall& wall, const Task& task, int first,
                int count) {
  Summary out;
  for (int seed = first; seed < first + count; ++seed) {
    const Outcome outcome = fly(parameters, wall, task, unsigned(seed));
    out.readings += outcome.reading;
    out.crashes += outcome.crashed;
    out.slid += outcome.slid;
    out.seconds += outcome.seconds / count;
    out.peak += outcome.peak / count;
    out.force_error += outcome.force_error / count;
    out.slide_error += outcome.slide_error / count;
    out.tilt += outcome.tilt / count;
    out.power += outcome.power / count;
    out.current = std::max(out.current, outcome.current);
    out.worst_peak = std::max(out.worst_peak, outcome.peak);
  }
  return out;
}

std::string describe(const Summary& summary, int flights) {
  std::ostringstream out;
  out << "\"flights\": " << flights << ", \"readings\": " << summary.readings
      << ", \"crashes\": " << summary.crashes << ", \"slid\": " << summary.slid
      << ", \"seconds\": " << summary.seconds << ", \"peak\": " << summary.peak
      << ", \"worst_peak\": " << summary.worst_peak << ", \"force_error\": " << summary.force_error
      << ", \"slide_error\": " << summary.slide_error << ", \"tilt\": " << summary.tilt
      << ", \"power\": " << summary.power << ", \"current\": " << summary.current;
  return out.str();
}

using Row = std::pair<std::string, std::function<Summary()>>;

std::string table(const std::vector<Row>& rows, int flights) {
  std::vector<std::string> out(rows.size());
  inParallel(int(rows.size()), [&](int i) {
    out[size_t(i)] =
        "{" + rows[size_t(i)].first + ", " + describe(rows[size_t(i)].second(), flights) + "}";
  });
  return list(out);
}

std::string number(const char* name, double value) {
  std::ostringstream out;
  out << "\"" << name << "\": " << value;
  return out.str();
}

// Both drones in rising wind, on seeds the tuning never saw.
std::string wind() {
  constexpr int kFlights = 200;
  std::vector<Row> rows;
  for (const double speed : {0, 2, 4, 6, 8, 10, 12}) {
    for (const bool tilted : {true, false}) {
      rows.push_back({number("wind", speed) + ", \"tilted\": " + (tilted ? "true" : "false"), [=] {
                        return flyMany(
                            inWind(tilted ? Parameters{} : Parameters::quadrotor(), speed), Wall{},
                            {}, 21001, kFlights);
                      }});
    }
  }
  return table(rows, kFlights);
}

// How far the rotors lean out against what the drone can then do: pushing, hovering, and readings
// in strong wind.
std::string cant() {
  constexpr int kFlights = 100;
  std::vector<Row> rows;
  for (const double degrees : {16, 20, 24, 28, 32, 36, 40, 44, 48}) {
    Parameters parameters = inWind({}, 10);
    parameters.cant = radians(degrees);
    rows.push_back({number("cant", degrees) + ", " +
                        number("push", pushLimit(parameters, 0, Vec3::UnitX())) + ", " +
                        number("hover_power", hoverPower(parameters)),
                    [=] { return flyMany(parameters, Wall{}, {}, 6001, kFlights); }});
  }
  return table(rows, kFlights);
}

// Walls that lean toward or away from the drone, next to what the rotor limits allow on paper.
std::string lean() {
  constexpr int kFlights = 60;
  std::vector<Row> rows;
  for (int degrees = -25; degrees <= 25; degrees += 5) {
    for (const double speed : {0, 6}) {
      const double angle = radians(degrees);
      const Parameters parameters = inWind({}, speed);
      rows.push_back({number("lean", degrees) + ", " + number("wind", speed) + ", " +
                          number("push", pushLimit(parameters, angle,
                                                   Vec3(std::cos(angle), 0, std::sin(angle)))) +
                          ", " +
                          number("pull", pushLimit(parameters, angle,
                                                   Vec3(-std::cos(angle), 0, -std::sin(angle)))),
                      [=] { return flyMany(parameters, Wall{angle, 0}, {}, 7001, kFlights); }});
    }
  }
  return table(rows, kFlights);
}

// Pressing at one place and then dragging the probe a meter along the wall.
std::string slide() {
  constexpr int kFlights = 100;
  std::vector<Row> rows;
  for (const double speed : {0, 4, 8}) {
    for (const double pace : {0.05, 0.1, 0.2}) {
      Parameters parameters = inWind({}, speed);
      parameters.slide_speed = pace;
      rows.push_back({number("wind", speed) + ", " + number("pace", pace),
                      [=] { return flyMany(parameters, Wall{}, {0, 0, 1, 0}, 8001, kFlights); }});
    }
  }
  return table(rows, kFlights);
}

// Up around a level pipe, where the probe has to keep turning to stay square to the surface.
std::string pipe() {
  constexpr int kFlights = 60;
  std::vector<Row> rows;
  for (const double radius : {0.4, 0.6, 1.0, 2.0}) {
    for (const double speed : {0, 6}) {
      rows.push_back({number("radius", radius) + ", " + number("wind", speed), [=] {
                        return flyMany(inWind({}, speed), Wall{0, radius}, {0, 0, 0, 0.1 * radius},
                                       9001, kFlights);
                      }});
    }
  }
  return table(rows, kFlights);
}

// How slow and how late the force loop may be.
std::string loop() {
  constexpr int kFlights = 40;
  std::vector<Row> rows;
  for (const int rate : {20, 50, 100, 500}) {
    for (const double latency : {0, 10, 20, 30, 40, 60, 80}) {
      Parameters parameters;
      parameters.force_rate = rate;
      parameters.force_latency = latency / 1000;
      rows.push_back({number("rate", rate) + ", " + number("latency", latency),
                      [=] { return flyMany(parameters, Wall{}, {}, 10001, kFlights); }});
    }
  }
  return table(rows, kFlights);
}

// The pull of the rotor wash along a wall is poorly known, so it is swept from none to four times
// the assumed one.
std::string suction() {
  constexpr int kFlights = 100;
  std::vector<Row> rows;
  for (const double share : {0.0, 0.05, 0.1, 0.2, 0.3, 0.4}) {
    Parameters parameters = inWind({}, 6);
    parameters.wall_suction = share;
    rows.push_back({number("suction", share),
                    [=] { return flyMany(parameters, Wall{}, {}, 11001, kFlights); }});
  }
  return table(rows, kFlights);
}

// Every value the controller cannot know, drawn at random for each flight, far beyond the usual
// ones.
std::string spread() {
  constexpr int kFlights = 200;
  std::vector<Row> rows;
  for (const double size : {0.0, 1.0, 2.0, 3.0}) {
    for (const double speed : {0, 8}) {
      rows.push_back({number("size", size) + ", " + number("wind", speed), [=] {
                        Summary sum;
                        for (int seed = 14001; seed < 14001 + kFlights; ++seed) {
                          std::mt19937 random(static_cast<unsigned>(seed));
                          std::uniform_real_distribution<double> uniform(-size, size);
                          Parameters parameters = inWind({}, speed);
                          parameters.mass_error = 0.04 + 0.03 * uniform(random);
                          parameters.thrust_error = -0.04 + 0.04 * uniform(random);
                          parameters.center_error =
                              0.004 * Vec3(uniform(random), uniform(random), uniform(random));
                          parameters.probe_stiffness *= 1 + 0.1 * uniform(random);
                          parameters.friction *= 1 + 0.25 * uniform(random);
                          parameters.motor_lag *= 1 + 0.15 * uniform(random);
                          parameters.drag_coefficient *= 1 + 0.2 * uniform(random);
                          const Summary one = flyMany(parameters, Wall{}, {}, seed, 1);
                          sum.readings += one.readings;
                          sum.crashes += one.crashes;
                          sum.worst_peak = std::max(sum.worst_peak, one.worst_peak);
                        }
                        return sum;
                      }});
    }
  }
  return table(rows, kFlights);
}

std::string approach() {
  constexpr int kFlights = 60;
  std::vector<Row> rows;
  for (const double speed : {0.05, 0.1, 0.15, 0.2, 0.3, 0.4, 0.5}) {
    for (const double stiffness : {3000.0, 20000.0}) {
      Parameters parameters = inWind({}, 4);
      parameters.approach_speed = parameters.touch_speed = speed;  // no slowing down
      parameters.probe_stiffness = stiffness;
      parameters.probe_damping *=
          std::sqrt(stiffness / 3000);  // the same share of critical damping
      rows.push_back({number("speed", speed) + ", " + number("stiffness", stiffness),
                      [=] { return flyMany(parameters, Wall{}, {}, 12001, kFlights); }});
    }
  }
  return table(rows, kFlights);
}

// What each part of the controller is worth in strong wind.
std::string parts() {
  constexpr int kFlights = 200;
  std::vector<Row> rows;
  const auto add = [&](const char* name, const std::function<void(Parameters&)>& change) {
    Parameters parameters = inWind({}, 10);
    change(parameters);
    rows.push_back({std::string("\"without\": \"") + name + "\"",
                    [=] { return flyMany(parameters, Wall{}, {}, 13001, kFlights); }});
  };
  add("nothing", [](Parameters&) {});
  add("wind", [](Parameters& parameters) { parameters.mean_wind = parameters.gust = 0; });
  add("wind and sensor bias", [](Parameters& parameters) {
    parameters.mean_wind = parameters.gust = parameters.force_bias = 0;
  });
  add("disturbance", [](Parameters& parameters) { parameters.estimate_disturbance = false; });
  add("motors", [](Parameters& parameters) { parameters.lead_motors = false; });
  add("slide sensor", [](Parameters& parameters) { parameters.slide_damping = 0; });
  add("grip", [](Parameters& parameters) { parameters.torque_cutoff = 0; });
  add("second try", [](Parameters& parameters) { parameters.tries = 1; });
  add("integral", [](Parameters& parameters) { parameters.force_integral = 0; });
  return table(rows, kFlights);
}

// One flight in strong wind, for the time plot.
std::string flight() {
  const Parameters parameters = inWind({}, 8);
  Simulation simulation(parameters, Wall{}, 5007);
  simulation.start({0, 0, 1, 0});
  std::vector<double> time;
  std::vector<double> force;
  std::vector<double> wind_speed;
  std::vector<double> distance;
  std::vector<int> phase;
  while (simulation.controller().phase() != Phase::kDone && simulation.time() < 60) {
    simulation.step();
    if (std::lround(simulation.time() * parameters.control_rate) % 25) {
      continue;
    }
    time.push_back(simulation.time());
    force.push_back(simulation.truth().force);
    wind_speed.push_back(simulation.wind().norm());
    distance.push_back(-simulation.motion().position.x() - parameters.tip.x());
    phase.push_back(int(simulation.controller().phase()));
  }
  std::ostringstream out;
  out << "{\"wind\": 8, \"reading\": " << (simulation.truth().reading ? "true" : "false")
      << ", \"slide_error\": " << simulation.truth().slide_error << ",\n \"time\": " << list(time)
      << ",\n \"force\": " << list(force) << ",\n \"wind_speed\": " << list(wind_speed)
      << ",\n \"distance\": " << list(distance) << ",\n \"phase\": " << list(phase) << "}\n";
  return out.str();
}

using Gains = std::array<double, 12>;
const std::array<const char*, 12> kGainNames = {
    "position_bandwidth", "attitude_bandwidth", "force_gain",        "force_integral",
    "contact_damping",    "observer_cutoff",    "attitude_integral", "slide_damping",
    "torque_cutoff",      "first_force",        "touch_speed",       "grip_trust"};

Parameters withGains(Parameters parameters, const Gains& gains) {
  parameters.position_bandwidth = gains[0];
  parameters.attitude_bandwidth = gains[1];
  parameters.force_gain = gains[2];
  parameters.force_integral = gains[3];
  parameters.contact_damping = gains[4];
  parameters.observer_cutoff = gains[5];
  parameters.attitude_integral = gains[6];
  parameters.slide_damping = gains[7];
  parameters.torque_cutoff = gains[8];
  parameters.first_force = gains[9];
  parameters.touch_speed = gains[10];
  parameters.grip_trust = gains[11];
  return parameters;
}

// Searches the same twelve gains for both drones with the same effort, on flights in 3 to 12 m/s of
// wind. Half of them have a force signal three times as late as it should be.
std::string tuning() {
  constexpr int kCandidates = 300;
  constexpr int kRounds = 5;
  constexpr int kKept = 8;
  constexpr int kTraining = 24;
  const Gains low = {0.8, 6, 0.01, 0.1, 0.5, 0.3, 0.05, 1, 0.1, 2, 0.015, 0.01};
  const Gains high = {12, 40, 1.2, 8, 80, 8, 8, 150, 8, 5, 0.1, 1};
  std::vector<std::string> rows;
  for (const bool tilted : {true, false}) {
    const Parameters base = tilted ? Parameters{} : Parameters::quadrotor();
    const auto score = [&](const Gains& gains) {
      double total = 0;
      for (int k = 0; k < kTraining; ++k) {
        Parameters parameters = withGains(inWind(base, 3 + 9.0 * k / (kTraining - 1)), gains);
        parameters.force_latency =
            k % 2 ? 0.03 : 0.01;  // gains that only work with a perfect force signal lose
        const Outcome outcome = fly(parameters, Wall{}, {}, unsigned(1000 + k), 30);
        total += outcome.reading + 0.3 * std::min(1.0, outcome.steadiest / base.hold) -
                 0.3 * outcome.crashed - 0.1 * std::min(outcome.force_error, 1.0) -
                 0.003 * outcome.seconds;
      }
      return total / kTraining;
    };
    std::mt19937 random(1);
    std::uniform_real_distribution<double> uniform(0, 1);
    std::vector<std::pair<double, Gains>> tried;
    for (int round = 0; round < kRounds; ++round) {
      std::vector<Gains> next(kCandidates);
      for (Gains& gains : next) {
        const Gains* parent = round ? &tried[size_t(uniform(random) * kKept)].second : nullptr;
        for (size_t k = 0; k < gains.size(); ++k) {
          gains[k] =
              parent ? std::clamp((*parent)[k] * std::exp((uniform(random) - 0.5) * 1.2 / round),
                                  low[k], high[k])
                     : low[k] * std::pow(high[k] / low[k], uniform(random));
        }
      }
      std::vector<double> scores(next.size());
      inParallel(kCandidates, [&](int i) { scores[size_t(i)] = score(next[size_t(i)]); });
      for (size_t i = 0; i < next.size(); ++i) {
        tried.push_back({scores[i], next[i]});
      }
      std::sort(tried.begin(), tried.end(),
                [](const auto& a, const auto& b) { return a.first > b.first; });
    }
    std::ostringstream row;
    row << "{\"tilted\": " << (tilted ? "true" : "false") << ", \"tried\": " << tried.size()
        << ", \"training_flights\": " << kTraining << ", \"score\": " << tried[0].first;
    for (size_t k = 0; k < kGainNames.size(); ++k) {
      row << ", \"" << kGainNames[k] << "\": " << tried[0].second[k];
    }
    rows.push_back(row.str() + "}");
  }
  return list(rows);
}
}  // namespace

int main(int argc, char** argv) {
  const std::pair<const char*, std::string (*)()> studies[] = {
      {"tuning", tuning}, {"wind", wind},         {"cant", cant},   {"lean", lean},
      {"slide", slide},   {"pipe", pipe},         {"loop", loop},   {"suction", suction},
      {"spread", spread}, {"approach", approach}, {"parts", parts}, {"flight", flight}};
  bool ran = false;
  for (const auto& [name, study] : studies) {
    if (argc > 1 && std::string(argv[1]) != name) {
      continue;
    }
    std::printf("%s\n", name);
    std::fflush(stdout);
    std::ofstream(std::string("results/") + name + ".json") << study();
    ran = true;
  }
  if (!ran) {
    return std::fprintf(stderr,
                        "studies: tuning wind cant lean slide pipe loop suction spread approach "
                        "parts flight\n"),
           1;
  }
}
