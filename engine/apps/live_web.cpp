// The simulation behind the project page, compiled to WebAssembly by tools/build_web.sh. Each drone on the page has
// its own slot.
#include <memory>

#include "drone/simulation.hpp"

using namespace drone;

namespace {
constexpr int kSlots = 3, kValues = 40, kDirections = 120;
std::unique_ptr<Simulation> slots[kSlots];
float state[kValues];
float reach[kDirections];
Wall walls[kSlots];
}  // namespace

extern "C" {

void live_create(int slot, int tilted, double mean_wind, double gust, double lean, int seed) {
  Parameters p = tilted ? Parameters{} : Parameters::quadrotor();
  p.mean_wind = mean_wind, p.gust = gust;
  walls[slot] = Wall{lean, 0};
  slots[slot] = std::make_unique<Simulation>(p, walls[slot], unsigned(seed), 1.6 * walls[slot].normal(Vec3::Zero()));
}

void live_go(int slot, double along, double up) { slots[slot]->start({along, up, 0, 0}); }
void live_wind(int slot, double mean, double gust) { slots[slot]->setWind(mean, gust); }
void live_shove(int slot, double x, double y, double z, double seconds) { slots[slot]->shove(Vec3(x, y, z), seconds); }

void live_step(int slot, int periods) {
  for (int i = 0; i < periods && !slots[slot]->crashed(); ++i) slots[slot]->step();
}

// Position (3), attitude by columns (9), force on the wall, asked force, phase, steady time, has reading, reading was
// good, gave up, crashed, wind (3), tilt, contacts lost, rotor speeds (6).
const float* live_state(int slot) {
  const Simulation& s = *slots[slot];
  float* out = state;
  for (int i = 0; i < 3; ++i) *out++ = float(s.motion().position(i));
  for (int c = 0; c < 3; ++c) for (int r = 0; r < 3; ++r) *out++ = float(s.motion().attitude(r, c));
  const Controller& c = s.controller();
  for (const double value : {s.truth().force, c.commandedForce(), double(c.phase()), c.steadyFor(), double(c.hasReading()), double(s.truth().reading), double(c.gaveUp()), double(s.crashed()),
                             s.wind().x(), s.wind().y(), s.wind().z(), s.truth().tilt, double(c.contactsLost())}) *out++ = float(value);
  for (int i = 0; i < s.rotorSpeed().size(); ++i) *out++ = float(s.rotorSpeed()(i));
  return state;
}

// Largest force at the probe in every direction of the vertical plane through it, while hovering at a pitch.
const float* live_reach(double cant, double pitch) {
  Parameters p;
  p.cant = cant;
  for (int i = 0; i < kDirections; ++i) {
    const double angle = 2 * kPi * i / kDirections;
    reach[i] = float(pushLimit(p, pitch, Vec3(std::cos(angle), 0, std::sin(angle))));
  }
  return reach;
}
double live_push(double cant, double pitch) {
  Parameters p;
  p.cant = cant;
  return pushLimit(p, pitch, Vec3(std::cos(pitch), 0, std::sin(pitch)));
}
double live_power(double cant) {
  Parameters p;
  p.cant = cant;
  return hoverPower(p);
}
}
