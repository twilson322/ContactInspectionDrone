#pragma once
#include <deque>

#include "drone/parameters.hpp"

namespace drone {

Mat3 skew(const Vec3& v);
Mat3 rotationBy(const Vec3& turn);                   // exponential map
Vec3 turnBetween(const Mat3& from, const Mat3& to);  // rotation vector in the frame of `from`

struct Motion {
  Vec3 position = Vec3::Zero(), velocity = Vec3::Zero(), spin = Vec3::Zero();
  Mat3 attitude = Mat3::Identity();
};  // spin in body axes

// Error-state Kalman filter: the IMU carries position, velocity and attitude between delayed
// position fixes, and the fixes correct them together with the IMU's biases.
class Estimator {
 public:
  Estimator(const Parameters& parameters, const Motion& start);
  void predict(const Vec3& gyro, const Vec3& accelerometer, double dt);
  // A fix describes where the drone was one latency ago, so it is compared with the estimate from
  // that time.
  void correct(const Vec3& position, const Mat3& attitude);

  const Motion& motion() const { return now_; }
  const Vec3& specificForce() const { return specific_force_; }  // world, m/s^2

 private:
  using Mat15 = Eigen::Matrix<double, 15, 15>;
  Parameters parameters_;
  Motion now_;
  Vec3 gyro_bias_ = Vec3::Zero(), accel_bias_ = Vec3::Zero(), specific_force_ = Vec3::Zero();
  Mat15 covariance_;
  std::deque<Motion> past_;
};

}  // namespace drone
