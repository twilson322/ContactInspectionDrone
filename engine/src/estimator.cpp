#include "drone/estimator.hpp"

#include <cmath>

namespace drone {

Mat3 skew(const Vec3& vector) {
  return (Mat3() << 0, -vector.z(), vector.y(), vector.z(), 0, -vector.x(), -vector.y(), vector.x(),
          0)
      .finished();
}

Mat3 rotationBy(const Vec3& turn) {
  const double angle = turn.norm();
  return angle < 1e-12 ? Mat3(Mat3::Identity() + skew(turn))
                       : Eigen::AngleAxisd(angle, turn / angle).toRotationMatrix();
}

Vec3 turnBetween(const Mat3& from, const Mat3& to) {
  const Eigen::AngleAxisd turn(Mat3(from.transpose() * to));
  return turn.angle() * turn.axis();
}

Estimator::Estimator(const Parameters& parameters, const Motion& start)
    : parameters_(parameters), now_(start) {
  Eigen::Matrix<double, 15, 1> spread;
  spread << Vec3::Constant(0.02), Vec3::Constant(0.05), Vec3::Constant(0.01),
      Vec3::Constant(parameters.gyro_bias), Vec3::Constant(parameters.accel_bias);
  covariance_ = spread.cwiseAbs2().asDiagonal();
}

void Estimator::predict(const Vec3& gyro, const Vec3& accelerometer, double dt) {
  now_.spin = gyro - gyro_bias_;
  const Vec3 force = accelerometer - accel_bias_;
  specific_force_ = now_.attitude * force;
  Mat15 transition = Mat15::Identity();
  transition.block<3, 3>(0, 3) = dt * Mat3::Identity();
  transition.block<3, 3>(3, 6) = -dt * now_.attitude * skew(force);
  transition.block<3, 3>(3, 12) = -dt * now_.attitude;
  transition.block<3, 3>(6, 6) = rotationBy(-dt * now_.spin);
  transition.block<3, 3>(6, 9) = -dt * Mat3::Identity();
  covariance_ = transition * covariance_ * transition.transpose();
  // Noise per sample, with slow drift allowed for the biases.
  constexpr double kDrift = 2e-3;
  covariance_.diagonal().segment<3>(3).array() += std::pow(dt * parameters_.accel_noise, 2);
  covariance_.diagonal().segment<3>(6).array() += std::pow(dt * parameters_.gyro_noise, 2);
  covariance_.diagonal().segment<3>(9).array() += std::pow(kDrift * 0.1, 2) * dt;
  covariance_.diagonal().segment<3>(12).array() += std::pow(kDrift, 2) * dt;

  const Vec3 acceleration = specific_force_ - Vec3(0, 0, kGravity);
  now_.position += dt * now_.velocity + 0.5 * dt * dt * acceleration;
  now_.velocity += dt * acceleration;
  now_.attitude = now_.attitude * rotationBy(dt * now_.spin);
  past_.push_back(now_);
  while (double(past_.size()) > parameters_.position_latency / dt + 1.5) {
    past_.pop_front();
  }
}

void Estimator::correct(const Vec3& position, const Mat3& attitude) {
  const Motion then = past_.empty() ? now_ : past_.front();
  Eigen::Matrix<double, 6, 1> surprise;
  surprise << position - then.position, turnBetween(then.attitude, attitude);
  Eigen::Matrix<double, 6, 15> measurement = Eigen::Matrix<double, 6, 15>::Zero();
  measurement.block<3, 3>(0, 0).setIdentity();
  measurement.block<3, 3>(3, 6).setIdentity();
  Eigen::Matrix<double, 6, 6> innovation_covariance =
      measurement * covariance_ * measurement.transpose();
  innovation_covariance.diagonal().head<3>().array() += std::pow(parameters_.position_noise, 2);
  innovation_covariance.diagonal().tail<3>().array() += std::pow(parameters_.attitude_noise, 2);
  const Eigen::Matrix<double, 15, 6> gain =
      covariance_ * measurement.transpose() * innovation_covariance.inverse();
  const Eigen::Matrix<double, 15, 1> fix = gain * surprise;
  const auto apply = [&](Motion& motion) {
    motion.position += fix.segment<3>(0);
    motion.velocity += fix.segment<3>(3);
    motion.attitude = motion.attitude * rotationBy(fix.segment<3>(6));
  };
  apply(now_);
  for (Motion& motion : past_) {
    apply(motion);
  }
  gyro_bias_ += fix.segment<3>(9);
  accel_bias_ += fix.segment<3>(12);
  covariance_ = (Mat15::Identity() - gain * measurement) * covariance_;
  covariance_ = 0.5 * (covariance_ + covariance_.transpose()).eval();
}

}  // namespace drone
