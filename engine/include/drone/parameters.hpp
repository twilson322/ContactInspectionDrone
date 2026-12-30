#pragma once
#include <Eigen/Dense>
#include <cmath>
#include <vector>

namespace drone {

using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;

constexpr double kGravity = 9.81;
constexpr double kPi = 3.14159265358979323846;
constexpr double radians(double degrees) {
  return degrees * kPi / 180;
}

inline Mat3 symmetric(double xx, double yy, double zz, double xz) {
  return (Mat3() << xx, 0, xz, 0, yy, 0, xz, 0, zz).finished();
}
inline Mat3 columns(const Vec3& first, const Vec3& second, const Vec3& third) {
  return (Mat3() << first, second, third).finished();
}

// Every tunable value, in SI units and radians.
struct Parameters {
  // Airframe. Six rotors tilted about their arms in alternating directions, or four upright ones on
  // the same mass. The upright one carries its pad on a ball joint, because it has to lean to push.
  bool tilted_rotors = true;
  int rotors = 6;
  // Mass, inertia and places come from the CAD model. Places are measured from the center of mass.
  double mass = 2.4705;
  Mat3 inertia = symmetric(0.02759, 0.12440, 0.14763, 0.00272);
  Vec3 arm_center{-0.0024, 0, 0.0104};  // where the axes of the six arms meet
  double arm = 0.25, cant = radians(36);
  // SunnySky X2216 at 1100 rpm per volt, 9 x 4.5 inch propeller, 4 cells, from the maker's test
  // table. The propeller may turn at 1220 rad/s.
  double thrust_coefficient = 8.6e-6,
         drag_ratio = 0.0155;                   // N/(rad/s)^2, and m of drag torque per N of thrust
  double least_speed = 150, most_speed = 1200;  // rad/s
  double motor_lag = 0.03;
  Vec3 tip{0.5476, 0, -0.0346};     // probe, ahead of the propellers
  Vec3 probe_axis = Vec3::UnitX();  // the way the probe points
  double pad_radius = 0.012;        // the pads touch with four points on this circle

  // What the controller does not know: wires and radio, weak motors, and where the center of mass
  // really is.
  double mass_error = 0.04, thrust_error = -0.04;
  Vec3 center_error{0.002, 0.002, 0.002};

  // Contact. A spring pushes the nose against a stop. The nose only moves, and the load cell only
  // notices, once the wall pushes harder than that. Four rubber pads touch the steel.
  double preload = 1.35, probe_stiffness = 3000, travel = 0.008;  // N, N/m, m
  double pad_stiffness = 2.8e5, side_stiffness = 6000;  // N/m, side is the bending of the tube
  double probe_damping = 4, side_damping = 10;          // N/(m/s)
  double bearing_friction = 0.05, friction = 0.4;       // N, -

  // Air.
  double mean_wind = 5, gust = 1.5;     // m/s, gust is the standard deviation
  double wind_direction = radians(30);  // from blowing along the wall, positive toward it
  Vec3 area{0.0276, 0.0376, 0.0738};    // m^2, seen from the front, the side and above
  Mat3 area_center = columns({0, 0, 0.0030}, {0.0809, 0, -0.0133}, {0.0246, 0, 0});
  double drag_coefficient = 1.1, rotor_drag = 0.25;  // -, N/(m/s)
  double rotor_height = 0.057;                       // m above the center of mass
  double wall_suction = 0.10,
         suction_reach = 0.25;  // share of thrust at the wall, and m over which it fades

  // Sensors.
  double gyro_noise = 0.004, gyro_bias = 0.005, accel_noise = 0.08, accel_bias = 0.05;
  double position_noise = 0.01, attitude_noise = radians(0.3), position_latency = 0.02;
  Vec3 range_center{0.5077, 0, -0.0346};  // four distance sensors on the probe's circuit board
  double range_arm = 0.031, range_noise = 0.001, range_bias = 0.001;
  double slide_noise = 2e-5;  // m, sensor of the nose's movement
  double force_noise = 0.05, force_bias = 0.1, force_cutoff = 50,
         force_latency = 0.01;  // N, N, Hz, s

  // Rates in Hz.
  int physics_rate = 2000, control_rate = 500, position_rate = 50, force_rate = 500;

  // Flight control. These gains and the first three under Contact come from the tuning study, for
  // each drone.
  double position_bandwidth = 6.4, attitude_bandwidth = 13.9, damping = 1.0,
         attitude_integral = 0.78;  // rad/s, rad/s, -, 1/s
  double observer_cutoff = 1.3;     // Hz, estimate of wind and wall suction
  double torque_cutoff = 1.21;      // Hz, estimate of what turns the drone, like the probe's grip
  double grip_trust = 0.0229;  // share of the observer's speed along the wall while touching it
  bool estimate_disturbance = true, lead_motors = true;

  // Contact.
  double force = 5, force_tolerance = 0.1;  // N, share of the force
  double place_tolerance = 0.05;            // m, a reading further off is at the wrong place
  double hold = 2, hold_limit = 12;         // s, needed for a reading, and allowed for one
  double force_gain = 0.0487, force_integral = 3.28, contact_damping = 22.3;  // -, 1/s, N/(m/s)
  double slide_damping = 44.2;  // N/(m/s), from the speed of the nose in its holder
  double first_force = 2;       // N, asked for at the first touch
  int tries = 3;
  double approach_speed = 0.1, touch_speed = 0.0594, standoff = 0.25, slide_speed = 0.1,
         slide_force = 3;
  double cruise_speed = 0.8, cruise_acceleration = 1.0;

  unsigned seed = 1;

  static Parameters quadrotor() {
    Parameters parameters;
    parameters.tilted_rotors = false;
    parameters.rotors = 4;
    parameters.cant = 0;
    parameters.thrust_coefficient *= 1.5;  // the same total thrust from four larger rotors
    // It pushes by leaning, so its arm points up by the lean at the set force, which keeps the push
    // level.
    const double lean = std::atan(parameters.force / (parameters.mass * kGravity));
    const Mat3 raised = Eigen::AngleAxisd(-lean, Vec3::UnitY()).toRotationMatrix();
    for (Vec3* place : {&parameters.tip, &parameters.probe_axis, &parameters.range_center}) {
      *place = raised * *place;
    }
    parameters.position_bandwidth = 3.96;
    parameters.attitude_bandwidth = 7.21;
    parameters.force_gain = 0.01;
    parameters.force_integral = 0.222;
    parameters.contact_damping = 1.64;
    parameters.observer_cutoff = 0.45;
    parameters.attitude_integral = 0.236;
    parameters.slide_damping = 62.5;
    parameters.torque_cutoff = 7.37;
    parameters.first_force = 5;
    parameters.touch_speed = 0.0205;
    parameters.grip_trust = 0.237;
    return parameters;
  }
};

}  // namespace drone
