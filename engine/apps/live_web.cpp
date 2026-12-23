// The simulation behind the project page, compiled to WebAssembly by tools/build_web.sh. Each drone
// on the page has its own slot.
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
  Parameters parameters = tilted ? Parameters{} : Parameters::quadrotor();
  parameters.mean_wind = mean_wind;
  parameters.gust = gust;
  walls[slot] = Wall{lean, 0};
  slots[slot] = std::make_unique<Simulation>(parameters, walls[slot], unsigned(seed),
                                             1.6 * walls[slot].normal(Vec3::Zero()));
}

void live_go(int slot, double along, double up) {
  slots[slot]->start({along, up, 0, 0});
}
void live_wind(int slot, double mean, double gust) {
  slots[slot]->setWind(mean, gust);
}
void live_shove(int slot, double x, double y, double z, double seconds) {
  slots[slot]->shove(Vec3(x, y, z), seconds);
}

void live_step(int slot, int periods) {
  for (int i = 0; i < periods && !slots[slot]->crashed(); ++i)
    slots[slot]->step();
}

// Position (3), attitude by columns (9), force on the wall, asked force, phase, steady time, has
// reading, reading was good, gave up, crashed, wind (3), tilt, contacts lost, rotor speeds (6).
const float* live_state(int slot) {
  const Simulation& simulation = *slots[slot];
  float* out = state;
  for (int i = 0; i < 3; ++i)
    *out++ = float(simulation.motion().position(i));
  for (int column = 0; column < 3; ++column)
    for (int row = 0; row < 3; ++row)
      *out++ = float(simulation.motion().attitude(row, column));
  const Controller& column = simulation.controller();
  for (const double value :
       {simulation.truth().force, column.commandedForce(), double(column.phase()),
        column.steadyFor(), double(column.hasReading()), double(simulation.truth().reading),
        double(column.gaveUp()), double(simulation.crashed()), simulation.wind().x(),
        simulation.wind().y(), simulation.wind().z(), simulation.truth().tilt,
        double(column.contactsLost())})
    *out++ = float(value);
  for (int i = 0; i < simulation.rotorSpeed().size(); ++i)
    *out++ = float(simulation.rotorSpeed()(i));
  return state;
}

// Largest force at the probe in every direction of the vertical plane through it, while hovering at
// a pitch.
const float* live_reach(double cant, double pitch) {
  Parameters parameters;
  parameters.cant = cant;
  for (int i = 0; i < kDirections; ++i) {
    const double angle = 2 * kPi * i / kDirections;
    reach[i] = float(pushLimit(parameters, pitch, Vec3(std::cos(angle), 0, std::sin(angle))));
  }
  return reach;
}
double live_push(double cant, double pitch) {
  Parameters parameters;
  parameters.cant = cant;
  return pushLimit(parameters, pitch, Vec3(std::cos(pitch), 0, std::sin(pitch)));
}
double live_power(double cant) {
  Parameters parameters;
  parameters.cant = cant;
  return hoverPower(parameters);
}
}
