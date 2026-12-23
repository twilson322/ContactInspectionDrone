#include "drone/simulation.hpp"

#include <algorithm>
#include <cmath>

namespace drone {
namespace {
constexpr double kAirDensity = 1.2;
constexpr double kPropellerEdge = 0.37;  // m, from the center to the outer edge of the propellers
constexpr double kBeamStart = 0.2, kBeamOffset = 0.08;  // m
constexpr double kWindPeriod = 0.01;                    // s
}  // namespace

Simulation::Simulation(const Parameters& parameters, const Wall& wall, unsigned seed,
                       const Vec3& start)
    : parameters_(parameters),
      wall_(wall),
      random_(seed),
      wind_(parameters, seed + 7919),
      true_map_(rotorMap(parameters)),
      estimator_(parameters,
                 [&] {
                   Motion motion;
                   motion.position = start;
                   return motion;
                 }()),
      controller_(parameters, wall) {
  state_.position = start;
  gyro_bias_ = noise(parameters.gyro_bias);
  accel_bias_ = noise(parameters.accel_bias);
  force_bias_ = noise(parameters.force_bias);
  const double hover =
      std::sqrt(parameters.mass * kGravity /
                (parameters.rotors * std::cos(parameters.cant) * parameters.thrust_coefficient));
  rotor_ = command_ = Eigen::VectorXd::Constant(parameters.rotors, hover);
}

Vec3 Simulation::noise(double size) {
  return size * Vec3(normal_(random_), normal_(random_), normal_(random_));
}

void Simulation::setWind(double mean, double gust) {
  parameters_.mean_wind = mean;
  parameters_.gust = gust;
  wind_ = Wind(parameters_, random_());
}

bool Simulation::crashed() const {
  return state_.position.norm() > 8 || wall_.distance(state_.position) < 0.2 ||
         state_.attitude(2, 2) < 0 || !state_.position.allFinite();
}

void Simulation::physics(double dt) {
  rotor_ += dt / parameters_.motor_lag * (command_ - rotor_);
  const double mass = parameters_.mass * (1 + parameters_.mass_error);
  const Eigen::VectorXd thrust =
      parameters_.thrust_coefficient * (1 + parameters_.thrust_error) * rotor_.cwiseAbs2();
  const Wrench body = true_map_ * thrust;
  const Mat3& attitude = state_.attitude;

  const double gap = wall_.distance(state_.position);
  const Vec3 out = wall_.normal(state_.position);
  // Air cannot blow through the wall, so the part of the wind that points at it dies out nearby.
  Vec3 air = wind_now_ - wind_now_.dot(out) * out * (1 - std::tanh(std::max(gap, 0.0)));
  const Vec3 slip = state_.velocity - air;
  Vec3 aero = -0.5 * kAirDensity * parameters_.drag_area * slip.norm() * slip -
              parameters_.rotor_drag * (slip - slip.dot(attitude.col(2)) * attitude.col(2));
  aero -= parameters_.wall_suction * thrust.sum() *
          std::exp(-std::max(0.0, gap - kPropellerEdge) / parameters_.suction_reach) * out;

  contact_ = pad_.step(parameters_, wall_, state_.position, attitude, state_.velocity,
                       attitude * state_.spin, dt);
  Vec3 force = attitude * body.head<3>() + aero + contact_.force;
  if (shove_left_ > 0) {
    force += shove_;
    shove_left_ -= dt;
  }
  const Vec3 torque = body.tail<3>() +
                      Vec3(0, 0, parameters_.pressure_center).cross(attitude.transpose() * aero) +
                      attitude.transpose() * contact_.torque;
  const Vec3 inertia = parameters_.inertia * (1 + parameters_.mass_error);
  const Vec3 spin_rate =
      (torque - state_.spin.cross(inertia.cwiseProduct(state_.spin))).cwiseQuotient(inertia);

  acceleration_ = force / mass;  // without gravity, as an accelerometer feels it
  state_.velocity += dt * (acceleration_ - Vec3(0, 0, kGravity));
  state_.position += dt * state_.velocity;
  state_.spin += dt * spin_rate;
  state_.attitude = Eigen::Quaterniond(Mat3(state_.attitude * rotationBy(dt * state_.spin)))
                        .normalized()
                        .toRotationMatrix();
}

std::array<double, 4> Simulation::rangeBeams() {
  static const std::array<Vec3, 4> offsets = {
      Vec3(kBeamStart, kBeamOffset, 0), Vec3(kBeamStart, 0, kBeamOffset),
      Vec3(kBeamStart, -kBeamOffset, 0), Vec3(kBeamStart, 0, -kBeamOffset)};
  std::array<double, 4> ranges;
  for (size_t i = 0; i < 4; ++i) {
    const Vec3 from = state_.position + state_.attitude * offsets[i];
    const Vec3 along = parameters_.tilted_rotors
                           ? Vec3(state_.attitude.col(0))
                           : Vec3(state_.attitude * parameters_.tip.normalized());
    double reach = 0;
    for (int k = 0; k < 30; ++k) {
      reach += wall_.distance(from + reach * along);
    }
    ranges[i] = reach + parameters_.range_noise * normal_(random_);
  }
  return ranges;
}

void Simulation::judge(double dt) {
  truth_.force = contact_.normal;
  truth_.peak = std::max(truth_.peak, contact_.normal);
  const Vec3 tip = state_.position + state_.attitude * parameters_.tip;
  truth_.tilt =
      parameters_.tilted_rotors
          ? std::acos(std::clamp(-state_.attitude.col(0).dot(wall_.normal(tip)), -1.0, 1.0))
          : 0;
  const bool good = std::abs(contact_.normal - parameters_.force) <
                    parameters_.force_tolerance * parameters_.force;
  truth_.window = good ? truth_.window + dt : 0;
  if (controller_.hasReading() && !had_reading_) {
    truth_.reading = truth_.window >= parameters_.hold - 0.05;
  }
  had_reading_ = controller_.hasReading();
  if (controller_.phase() == Phase::kSlide && controller_.slid() > 0) {
    ++slide_samples_;
    const double samples = double(slide_samples_);
    const double miss = contact_.normal - parameters_.slide_force;
    truth_.slide_error =
        std::sqrt((std::pow(truth_.slide_error, 2) * (samples - 1) + miss * miss) / samples);
    truth_.slide_low =
        slide_samples_ == 1 ? contact_.normal : std::min(truth_.slide_low, contact_.normal);
    truth_.slide_high = std::max(truth_.slide_high, contact_.normal);
  }
}

void Simulation::step() {
  const double dt = 1.0 / parameters_.control_rate;
  const double small = 1.0 / parameters_.physics_rate;
  for (int i = 0; i < parameters_.physics_rate / parameters_.control_rate; ++i) {
    if (wind_left_ <= 0) {
      wind_now_ = wind_.step(kWindPeriod);
      wind_left_ += kWindPeriod;
    }
    wind_left_ -= small;
    physics(small);
    // The force sensor filters its signal before it is sampled.
    const Vec3 felt =
        state_.attitude.transpose() * contact_.force + force_bias_ +
        noise(parameters_.force_noise *
              std::sqrt(parameters_.physics_rate / (2 * kPi * parameters_.force_cutoff)));
    measured_force_ +=
        (1 - std::exp(-2 * kPi * parameters_.force_cutoff * small)) * (felt - measured_force_);
  }
  time_ += dt;

  estimator_.predict(
      state_.spin + gyro_bias_ + noise(parameters_.gyro_noise),
      state_.attitude.transpose() * acceleration_ + accel_bias_ + noise(parameters_.accel_noise),
      dt);
  past_.push_back(state_);
  while (double(past_.size()) > parameters_.position_latency / dt + 1.5) {
    past_.pop_front();
  }
  if (time_ >= next_fix_) {
    next_fix_ += 1.0 / parameters_.position_rate;
    estimator_.correct(past_.front().position + noise(parameters_.position_noise),
                       past_.front().attitude * rotationBy(noise(parameters_.attitude_noise)));
    controller_.look(rangeBeams(), estimator_.motion());
  }
  force_past_.push_back(measured_force_);
  while (double(force_past_.size()) > parameters_.force_latency / dt + 1.5) {
    force_past_.pop_front();
  }
  Sensed sensed;
  sensed.probe_force = force_past_.front();
  sensed.rotor_speed = rotor_;
  command_ = controller_.step(estimator_.motion(), estimator_.specificForce(), sensed, dt);
  judge(dt);
}

}  // namespace drone
