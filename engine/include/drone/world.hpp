#pragma once
#include <array>
#include <random>

#include "drone/parameters.hpp"

namespace drone {

// A flat wall leaning by `lean` from vertical (positive leans over the drone), or a pipe with a
// level axis. World axes: x points into the wall, y runs along it, z is up. The wall passes through
// the origin.
struct Wall {
  double lean = 0;
  double pipe_radius = 0;  // m, 0 for a flat wall

  double distance(const Vec3& point) const;     // m, negative inside the wall
  Vec3 normal(const Vec3& point) const;         // unit, out of the wall
  Vec3 surface(double along, double up) const;  // up is measured on the surface, from the origin
};

// Dryden turbulence on top of a mean wind.
class Wind {
 public:
  Wind(const Parameters& parameters, unsigned seed);
  Vec3 step(double dt);  // m/s, far from the wall

 private:
  Vec3 mean_;
  double speed_, gust_;
  std::array<double, 5> state_{};
  std::mt19937 random_;
  std::normal_distribution<double> normal_;
};

struct ContactForce {
  Vec3 force = Vec3::Zero(), torque = Vec3::Zero();
  double normal = 0;
};  // world, about the center of mass

// Probe pad on the wall: springs at four points, each with friction that sticks before it slips.
class ProbePad {
 public:
  ContactForce step(const Parameters& parameters, const Wall& wall, const Vec3& position,
                    const Mat3& attitude, const Vec3& velocity, const Vec3& spin_in_world,
                    double dt);

 private:
  std::array<Vec3, 4> stretch_{Vec3::Zero(), Vec3::Zero(), Vec3::Zero(), Vec3::Zero()};
};

}  // namespace drone
