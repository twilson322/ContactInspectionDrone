#pragma once
#include <deque>
#include <random>

#include "drone/controller.hpp"

namespace drone {

// What the wall felt, as opposed to what the drone measured.
struct Truth {
  double force = 0, tilt = 0;  // N, and rad between probe and wall
  double peak = 0;             // N, largest force so far
  double window = 0;           // s, how long the force has stayed inside the tolerance
  bool reading = false;        // the last reading was good by these numbers too
  double slide_error = 0,
         slide_path = 0;  // rms force error, N, and rms distance from the line, m, while sliding
  double slide_low = 0, slide_high = 0;  // N
};

class Simulation {
 public:
  Simulation(const Parameters& parameters, const Wall& wall, unsigned seed,
             const Vec3& start = Vec3(-1.6, 0, 0));
  Simulation(const Simulation&) = delete;

  void start(const Task& task) {
    place_ = wall_.surface(task.along, task.up);
    controller_.start(task, estimator_.motion());
    truth_ = {};
    slide_samples_ = 0;
  }
  void step();  // one control period
  void shove(const Vec3& force, double seconds) {
    shove_ = force;
    shove_left_ = seconds;
  }
  void setWind(double mean, double gust);

  double time() const { return time_; }
  const Motion& motion() const { return state_; }
  const Vec3& wind() const { return wind_now_; }
  const Truth& truth() const { return truth_; }
  const Controller& controller() const { return controller_; }
  const Estimator& estimator() const { return estimator_; }
  const Eigen::VectorXd& rotorSpeed() const { return rotor_; }
  const Parameters& parameters() const { return parameters_; }
  double measuredForce() const { return measured_slide_ > 1e-4 ? measured_force_ : 0; }
  bool crashed() const;

 private:
  void physics(double dt);
  void judge(double dt);
  Vec3 noise(double size);
  std::array<double, 4> rangeBeams();

  Parameters parameters_;
  Wall wall_;
  std::mt19937 random_;
  std::normal_distribution<double> normal_;
  Wind wind_;
  ProbePad pad_;
  RotorMap true_map_;
  Motion state_;
  Eigen::VectorXd rotor_, command_;
  Vec3 acceleration_ = Vec3(0, 0, 0), wind_now_ = Vec3::Zero(), gyro_bias_, accel_bias_;
  double force_bias_ = 0, measured_force_ = 0, measured_slide_ = 0;
  std::array<double, 4> range_bias_{};
  ContactForce contact_;
  Estimator estimator_;
  Controller controller_;
  std::deque<Motion> past_;
  std::deque<std::array<double, 2>> force_past_;
  double time_ = 0, next_fix_ = 0, wind_scale_ = 1, wind_left_ = 0;
  Vec3 shove_ = Vec3::Zero();
  double shove_left_ = 0;
  Vec3 place_ = Vec3::Zero();
  Truth truth_;
  long slide_samples_ = 0;
  bool had_reading_ = false;
};

}  // namespace drone
