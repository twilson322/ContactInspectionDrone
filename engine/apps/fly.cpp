// Flies one inspection and prints what happened, or writes a log. Usage: fly [--name value ...]
#include <cstdio>
#include <cstring>
#include <string>

#include "drone/simulation.hpp"

using namespace drone;

int main(int argc, char** argv) {
  bool quad = false;
  bool log = false;
  double lean = 0;
  double pipe = 0;
  double slide = 0;
  double slide_up = 0;
  double wind = -1;
  double gust = -1;
  int seeds = 1;
  int first = 1;
  for (int i = 1; i < argc; ++i) {
    const std::string name = argv[i];
    if (name == "--quad") {
      quad = true;
      continue;
    }
    if (name == "--log") {
      log = true;
      continue;
    }
    if (i + 1 >= argc) {
      return std::fprintf(stderr, "missing value for %s\n", name.c_str()), 1;
    }
    const double value = std::atof(argv[++i]);
    if (name == "--lean") {
      lean = radians(value);
    } else if (name == "--pipe") {
      pipe = value;
    } else if (name == "--slide") {
      slide = value;
    } else if (name == "--slide-up") {
      slide_up = value;
    } else if (name == "--wind") {
      wind = value;
    } else if (name == "--gust") {
      gust = value;
    } else if (name == "--seeds") {
      seeds = int(value);
    } else if (name == "--seed") {
      first = int(value);
    } else {
      return std::fprintf(stderr,
                          "options: --quad --log --lean deg --pipe m --slide m --slide-up m --wind "
                          "m/s --gust m/s --seed n --seeds n\n"),
             1;
    }
  }
  Parameters parameters = quad ? Parameters::quadrotor() : Parameters{};
  if (wind >= 0) {
    parameters.mean_wind = wind;
  }
  if (gust >= 0) {
    parameters.gust = gust;
  }
  int good = 0;
  for (int seed = first; seed < first + seeds; ++seed) {
    Simulation simulation(parameters, Wall{lean, pipe}, unsigned(seed));
    simulation.start({0, 0, slide, slide_up});
    if (log) {
      std::printf("time,phase,x,y,z,force,measured,tilt_deg,wind\n");
    }
    while (simulation.time() < 60 && simulation.controller().phase() != Phase::kDone &&
           !simulation.crashed()) {
      simulation.step();
      if (log && long(simulation.time() * parameters.control_rate + 0.5) % 5 == 0) {
        const Vec3& position = simulation.motion().position;
        std::printf("%.3f,%d,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.2f\n", simulation.time(),
                    int(simulation.controller().phase()), position.x(), position.y(), position.z(),
                    simulation.truth().force, simulation.measuredForce(),
                    simulation.truth().tilt * 180 / kPi, simulation.wind().norm());
      }
    }
    good += simulation.truth().reading;
    if (!log && seeds <= 12) {
      std::printf(
          "seed %d: %s after %.1f s, peak %.1f N, contact lost %d times, slide rms %.2f N (%.1f to "
          "%.1f)%s\n",
          seed, simulation.truth().reading ? "good reading" : "no reading", simulation.time(),
          simulation.truth().peak, simulation.controller().contactsLost(),
          simulation.truth().slide_error, simulation.truth().slide_low,
          simulation.truth().slide_high, simulation.crashed() ? ", crashed" : "");
    }
  }
  if (!log) {
    std::printf("%d of %d readings good\n", good, seeds);
  }
}
