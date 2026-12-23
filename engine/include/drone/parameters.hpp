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

// Every tunable value, in SI units and radians.
struct Parameters {
  // Airframe. Six rotors tilted about their arms in alternating directions, or four upright ones on
  // the same mass. The upright one carries its pad on a ball joint, because it has to lean to push.
  bool tilted_rotors = true;
  int rotors = 6;
  double mass = 3.0;
  Vec3 inertia{0.055, 0.075, 0.105};
  double arm = 0.25, cant = radians(32);
  double thrust_coefficient = 8e-6,
         drag_ratio = 0.016;                    // N/(rad/s)^2, and m of drag torque per N of thrust
  double least_speed = 150, most_speed = 1100;  // rad/s
  double motor_lag = 0.03;
  Vec3 tip{0.55, 0, 0};       // probe, ahead of the propellers
  double pad_radius = 0.012;  // the pad touches with four points on this circle

  // What the controller does not know: how far the drone differs from its data sheet.
  double mass_error = 0.02, thrust_error = -0.04;

  // Contact. The probe sits in a spring-loaded holder, in series with the steel.
  double probe_stiffness = 3000, wall_stiffness = 1e6, probe_damping = 80, friction = 0.4;

  // Air.
  double mean_wind = 5, gust = 1.5;     // m/s, gust is the standard deviation
  double wind_direction = radians(30);  // from blowing along the wall, positive toward it
  double drag_area = 0.05, rotor_drag = 0.25,
         pressure_center = 0.03;  // m^2, N/(m/s), m above the center of mass
  double wall_suction = 0.10,
         suction_reach = 0.25;  // share of thrust at the wall, and m over which it fades

  // Sensors.
  double gyro_noise = 0.004, gyro_bias = 0.005, accel_noise = 0.08, accel_bias = 0.05;
  double position_noise = 0.01, attitude_noise = radians(0.3), position_latency = 0.02;
  double range_noise = 0.005;  // four beams around the probe
  double force_noise = 0.05, force_bias = 0.1, force_cutoff = 50,
         force_latency = 0.01;  // N, N, Hz, s

  // Rates in Hz.
  int physics_rate = 2000, control_rate = 500, position_rate = 50, force_rate = 250;

  // Flight control. These gains and the first three under Contact come from the tuning study, for
  // each drone.
  double position_bandwidth = 1.54, attitude_bandwidth = 12, damping = 1.0,
         attitude_integral = 0.64;  // rad/s, rad/s, -, 1/s
  double observer_cutoff = 0.68;    // Hz, estimate of wind and wall suction
  bool estimate_disturbance = true, lead_motors = true;

  // Contact.
  double force = 5, force_tolerance = 0.1;  // N, share of the force
  double hold = 2, hold_limit = 12;         // s, needed for a reading, and allowed for one
  double force_gain = 0.23, force_integral = 5.7, contact_damping = 2.9;  // -, 1/s, N/(m/s)
  double approach_speed = 0.1, standoff = 0.25, slide_speed = 0.1, slide_force = 3;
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
    parameters.tip = 0.55 * Vec3(std::cos(lean), 0, std::sin(lean));
    parameters.position_bandwidth = 1.7;
    parameters.attitude_bandwidth = 17.3;
    parameters.attitude_integral = 0.43;
    parameters.observer_cutoff = 0.34;
    parameters.force_gain = 0.61;
    parameters.force_integral = 0.1;
    parameters.contact_damping = 1.1;
    return parameters;
  }
};

}  // namespace drone
