#include "drone/estimator.hpp"

#include <cmath>

namespace drone {

Mat3 skew(const Vec3& v) { return (Mat3() << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0).finished(); }

Mat3 rotationBy(const Vec3& turn) {
  const double angle = turn.norm();
  return angle < 1e-12 ? Mat3(Mat3::Identity() + skew(turn)) : Eigen::AngleAxisd(angle, turn / angle).toRotationMatrix();
}

Vec3 turnBetween(const Mat3& from, const Mat3& to) {
  const Eigen::AngleAxisd turn(Mat3(from.transpose() * to));
  return turn.angle() * turn.axis();
}

Estimator::Estimator(const Parameters& p, const Motion& start) : p_(p), now_(start) {
  Eigen::Matrix<double, 15, 1> spread;
  spread << Vec3::Constant(0.02), Vec3::Constant(0.05), Vec3::Constant(0.01), Vec3::Constant(p.gyro_bias), Vec3::Constant(p.accel_bias);
  covariance_ = spread.cwiseAbs2().asDiagonal();
}

void Estimator::predict(const Vec3& gyro, const Vec3& accelerometer, double dt) {
  now_.spin = gyro - gyro_bias_;
  const Vec3 force = accelerometer - accel_bias_;
  specific_force_ = now_.attitude * force;
  Mat15 F = Mat15::Identity();
  F.block<3, 3>(0, 3) = dt * Mat3::Identity();
  F.block<3, 3>(3, 6) = -dt * now_.attitude * skew(force);
  F.block<3, 3>(3, 12) = -dt * now_.attitude;
  F.block<3, 3>(6, 6) = rotationBy(-dt * now_.spin);
  F.block<3, 3>(6, 9) = -dt * Mat3::Identity();
  covariance_ = F * covariance_ * F.transpose();
  // Noise per sample, with slow drift allowed for the biases.
  constexpr double kDrift = 2e-3;
  covariance_.diagonal().segment<3>(3).array() += std::pow(dt * p_.accel_noise, 2);
  covariance_.diagonal().segment<3>(6).array() += std::pow(dt * p_.gyro_noise, 2);
  covariance_.diagonal().segment<3>(9).array() += std::pow(kDrift * 0.1, 2) * dt;
  covariance_.diagonal().segment<3>(12).array() += std::pow(kDrift, 2) * dt;

  const Vec3 acceleration = specific_force_ - Vec3(0, 0, kGravity);
  now_.position += dt * now_.velocity + 0.5 * dt * dt * acceleration;
  now_.velocity += dt * acceleration;
  now_.attitude = now_.attitude * rotationBy(dt * now_.spin);
  past_.push_back(now_);
  while (double(past_.size()) > p_.position_latency / dt + 1.5) past_.pop_front();
}

void Estimator::correct(const Vec3& position, const Mat3& attitude) {
  const Motion then = past_.empty() ? now_ : past_.front();
  Eigen::Matrix<double, 6, 1> surprise;
  surprise << position - then.position, turnBetween(then.attitude, attitude);
  Eigen::Matrix<double, 6, 15> H = Eigen::Matrix<double, 6, 15>::Zero();
  H.block<3, 3>(0, 0).setIdentity();
  H.block<3, 3>(3, 6).setIdentity();
  Eigen::Matrix<double, 6, 6> S = H * covariance_ * H.transpose();
  S.diagonal().head<3>().array() += std::pow(p_.position_noise, 2);
  S.diagonal().tail<3>().array() += std::pow(p_.attitude_noise, 2);
  const Eigen::Matrix<double, 15, 6> K = covariance_ * H.transpose() * S.inverse();
  const Eigen::Matrix<double, 15, 1> fix = K * surprise;
  const auto apply = [&](Motion& m) {
    m.position += fix.segment<3>(0);
    m.velocity += fix.segment<3>(3);
    m.attitude = m.attitude * rotationBy(fix.segment<3>(6));
  };
  apply(now_);
  for (Motion& m : past_) apply(m);
  gyro_bias_ += fix.segment<3>(9);
  accel_bias_ += fix.segment<3>(12);
  covariance_ = (Mat15::Identity() - K * H) * covariance_;
  covariance_ = 0.5 * (covariance_ + covariance_.transpose()).eval();
}

}  // namespace drone
