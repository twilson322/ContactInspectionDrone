#pragma once
#include "drone/airframe.hpp"
#include "drone/estimator.hpp"
#include "drone/world.hpp"

namespace drone {

enum class Phase { kTravel, kApproach, kPress, kSlide, kRetreat, kDone };

// One place to measure, given on the wall as the drawings show it. With a slide, the probe is then
// dragged on.
struct Task {
  double along = 0, up = 0;
  double slide_along = 0, slide_up = 0;
};

struct Sensed {
  double push = 0;              // N along the probe, 0 as long as the nose rests on its stop
  double slide = 0;             // m, how far the nose has moved into its holder
  Eigen::VectorXd rotor_speed;  // rad/s
};

// Flies to a place, presses the probe on the wall until the force has been steady for long enough,
// slides if asked and backs away. It sees the world only through the estimator, the load cell and
// the slide sensor of the probe, the distance sensors and rotor speeds.
class Controller {
 public:
  Controller(const Parameters& parameters, const Wall& drawing);

  void start(const Task& task, const Motion& now);
  void look(const std::array<double, 4>& ranges, const Motion& now);  // range beams, m
  Eigen::VectorXd step(const Motion& now, const Vec3& specific_force, const Sensed& sensed,
                       double dt);  // rotor speeds

  Phase phase() const { return phase_; }
  bool hasReading() const { return reading_; }
  bool gaveUp() const { return gave_up_; }
  double steadyFor() const { return steady_; }
  double commandedForce() const { return force_target_; }
  int contactsLost() const { return contacts_lost_; }
  const Vec3& wallNormal() const { return normal_; }
  const Vec3& disturbance() const { return disturbance_; }
  double slid() const { return slid_; }

  static Mat3 facing(const Vec3& normal);  // probe along -normal, level from side to side

 private:
  Mat3 leaning(const Vec3& up) const;  // heading at the wall with a given body axis pointing up
  void enter(Phase phase);
  double pressCommand(double measured, double speed_into_wall, double slide, double dt);
  void retry();

  Parameters parameters_;
  Wall drawing_;
  RotorMap map_;
  Task task_;
  Phase phase_ = Phase::kDone;
  bool reading_ = false, gave_up_ = false;
  double in_phase_ = 0, steady_ = 0, touching_ = 0, apart_ = 0, slid_ = 0;
  Vec3 normal_, tip_reference_ = Vec3::Zero(), tip_velocity_ = Vec3::Zero();
  double gap_ = 1e9;    // m, between the pads and the wall, from the distance sensors
  double advance_ = 0;  // m, how far the approach has moved in from the standoff
  Vec3 disturbance_ = Vec3::Zero(), torque_disturbance_ = Vec3::Zero(), spin_before_ = Vec3::Zero(),
       torque_integral_ = Vec3::Zero();
  double force_target_ = 0, force_integral_ = 0, press_ = 0, since_force_step_ = 1e9;
  double slide_before_ = 0, slide_speed_ = 0;
  int contacts_lost_ = 0, tries_left_ = 0;
};

}  // namespace drone
