// Flies one inspection and prints what happened, or writes a log. Usage: fly [--name value ...]
#include <cstdio>
#include <cstring>
#include <string>

#include "drone/simulation.hpp"

using namespace drone;

int main(int argc, char** argv) {
  bool quad = false, log = false;
  double lean = 0, pipe = 0, slide = 0, slide_up = 0, wind = -1, gust = -1;
  int seeds = 1, first = 1;
  for (int i = 1; i < argc; ++i) {
    const std::string name = argv[i];
    if (name == "--quad") { quad = true; continue; }
    if (name == "--log") { log = true; continue; }
    if (i + 1 >= argc) return std::fprintf(stderr, "missing value for %s\n", name.c_str()), 1;
    const double value = std::atof(argv[++i]);
    if (name == "--lean") lean = radians(value);
    else if (name == "--pipe") pipe = value;
    else if (name == "--slide") slide = value;
    else if (name == "--slide-up") slide_up = value;
    else if (name == "--wind") wind = value;
    else if (name == "--gust") gust = value;
    else if (name == "--seeds") seeds = int(value);
    else if (name == "--seed") first = int(value);
    else return std::fprintf(stderr, "options: --quad --log --lean deg --pipe m --slide m --slide-up m --wind m/s --gust m/s --seed n --seeds n\n"), 1;
  }
  Parameters p = quad ? Parameters::quadrotor() : Parameters{};
  if (wind >= 0) p.mean_wind = wind;
  if (gust >= 0) p.gust = gust;
  int good = 0;
  for (int seed = first; seed < first + seeds; ++seed) {
    Simulation s(p, Wall{lean, pipe}, unsigned(seed));
    s.start({0, 0, slide, slide_up});
    if (log) std::printf("time,phase,x,y,z,force,measured,tilt_deg,wind\n");
    while (s.time() < 60 && s.controller().phase() != Phase::kDone && !s.crashed()) {
      s.step();
      if (log && long(s.time() * p.control_rate + 0.5) % 5 == 0) {
        const Vec3& x = s.motion().position;
        std::printf("%.3f,%d,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.2f\n", s.time(), int(s.controller().phase()), x.x(), x.y(), x.z(), s.truth().force, s.measuredForce(), s.truth().tilt * 180 / kPi, s.wind().norm());
      }
    }
    good += s.truth().reading;
    if (!log && seeds <= 12)
      std::printf("seed %d: %s after %.1f s, peak %.1f N, contact lost %d times, slide rms %.2f N (%.1f to %.1f)%s\n", seed, s.truth().reading ? "good reading" : "no reading", s.time(), s.truth().peak,
                  s.controller().contactsLost(), s.truth().slide_error, s.truth().slide_low, s.truth().slide_high, s.crashed() ? ", crashed" : "");
  }
  if (!log) std::printf("%d of %d readings good\n", good, seeds);
}
