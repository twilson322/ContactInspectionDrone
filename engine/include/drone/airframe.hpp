#pragma once
#include "drone/parameters.hpp"

namespace drone {

using Vec6 = Eigen::Matrix<double, 6, 1>;
using Wrench = Vec6;  // force, then torque about the center of mass
using RotorMap = Eigen::Matrix<double, 6, Eigen::Dynamic>;  // rotor thrusts to body wrench

RotorMap rotorMap(const Parameters& parameters);

double leastThrust(const Parameters& parameters);
double mostThrust(const Parameters& parameters);

// Rotor thrusts within limits that come closest to a body wrench. Torque matters most, then force
// along the probe.
Eigen::VectorXd allocate(const Parameters& parameters, const RotorMap& map, const Wrench& wanted);

// Largest force the drone can add in a direction while it hovers with its probe raised by `pitch`,
// torque balanced with that force acting at the probe. Negative if it cannot hover at that pitch at
// all.
double pushLimit(const Parameters& parameters, double pitch, const Vec3& direction_in_world);

// Mechanical power needed to hover level, as a multiple of the same airframe with upright rotors.
double motorPower(double thrust);  // W from the battery for one motor
double hoverPower(const Parameters& parameters);

}  // namespace drone
