#include "drone/controller.hpp"

#include <algorithm>
#include <cmath>

namespace drone {
namespace {
constexpr double kTouch = 2e-4;  // m, slide of the nose that counts as a touch
constexpr double kTouchTime = 0.004, kApartTime = 0.15;  // s
constexpr double kSlowDown = 1.5;   // 1/s, how the approach gets slower near the wall
constexpr double kSlowFrom = 0.01;  // m, off the wall, from where it creeps
constexpr double kNearby = 0.03;    // m, off the wall, from where it may close in again
// Share of the tolerance that a reading may use, because the force sensor is a little wrong. In
// strong wind it settles for less certainty after a while.
constexpr double kStrict = 0.6, kLoose = 0.8, kStrictTime = 4;  // -, -, s
constexpr double kRamp = 0.5;                                   // s, to full force
constexpr double kNormalTime = 0.35;  // s, smoothing of the wall direction
constexpr double kSeeWall = 1.2;      // m, range at which the beams are trusted
constexpr double kDeepest = 0.08;     // m, how far past the drawing's wall the approach may aim
constexpr double kSlideTime = 0.008;  // s, smoothing of the nose's speed
constexpr double kMotorLead = 1.6;    // overdrive that makes up for part of the motor lag
constexpr double kMostLean = 0.6;     // rad, for the drone that has to lean

double limited(double value, double limit) {
  return std::clamp(value, -limit, limit);
}
Vec3 limited(const Vec3& vector, double limit) {
  return vector.norm() > limit ? Vec3(vector * limit / vector.norm()) : vector;
}
}  // namespace

Controller::Controller(const Parameters& parameters, const Wall& drawing)
    : parameters_(parameters),
      drawing_(drawing),
      map_(rotorMap(parameters)),
      normal_(drawing.normal(Vec3::Zero())) {}

Mat3 Controller::facing(const Vec3& normal) {
  Mat3 attitude;
  attitude.col(0) = -normal;
  attitude.col(1) = Vec3::UnitZ().cross(attitude.col(0)).normalized();
  attitude.col(2) = attitude.col(0).cross(attitude.col(1));
  return attitude;
}

Mat3 Controller::leaning(const Vec3& up) const {
  Mat3 attitude;
  attitude.col(2) = up;
  attitude.col(1) = up.cross(Vec3(-normal_)).normalized();
  attitude.col(0) = attitude.col(1).cross(up);
  return attitude;
}

void Controller::enter(Phase phase) {
  phase_ = phase;
  in_phase_ = steady_ = touching_ = apart_ = 0;
  if (phase == Phase::kPress) {
    force_target_ = parameters_.first_force;
    force_integral_ = 0;
    since_force_step_ = 1e9;
  }
  if (phase == Phase::kApproach) {
    advance_ = 0;
  }
}

void Controller::start(const Task& task, const Motion& now) {
  task_ = task;
  reading_ = gave_up_ = false;
  slid_ = 0;
  contacts_lost_ = 0;
  tries_left_ = parameters_.tries;
  tip_reference_ = now.position + now.attitude * parameters_.tip;
  tip_velocity_ = now.velocity;
  enter(Phase::kTravel);
}

void Controller::retry() {
  gave_up_ = --tries_left_ <= 0;
  enter(gave_up_ ? Phase::kRetreat : Phase::kTravel);
}

void Controller::look(const std::array<double, 4>& ranges, const Motion& now) {
  gap_ = 1e9;
  const double farthest = *std::max_element(ranges.begin(), ranges.end());
  if (farthest > kSeeWall) {
    return;
  }
  // Beams left, up, right and down of the probe. Opposite pairs give the slopes, which keeps a
  // curved wall unbiased.
  const double kSpan = 2 * parameters_.range_arm;
  gap_ = (ranges[0] + ranges[1] + ranges[2] + ranges[3]) / 4 -
         parameters_.probe_axis.dot(parameters_.tip - parameters_.range_center);
  const Vec3 across(ranges[0] - ranges[2], kSpan, 0);
  const Vec3 upward(ranges[1] - ranges[3], 0, kSpan);
  const Vec3 seen = now.attitude * upward.cross(across).normalized();
  const double share = 1 - std::exp(-1 / (parameters_.position_rate * kNormalTime));
  normal_ = (normal_ + share * (seen - normal_)).normalized();
}

double Controller::pressCommand(double measured, double speed_into_wall, double slide, double dt) {
  slide_speed_ += (1 - std::exp(-dt / kSlideTime)) * ((slide - slide_before_) / dt - slide_speed_);
  slide_before_ = slide;
  since_force_step_ += dt;
  if (since_force_step_ < 1.0 / parameters_.force_rate - 1e-9) {
    return press_;
  }
  const double step = std::min(since_force_step_, 1.0 / parameters_.force_rate);
  since_force_step_ = 0;
  const double missing = force_target_ - measured;
  force_integral_ = limited(force_integral_ + parameters_.force_integral * missing * step,
                            0.6 * parameters_.force);
  press_ = force_target_ + parameters_.force_gain * missing + force_integral_ -
           parameters_.contact_damping * speed_into_wall - parameters_.slide_damping * slide_speed_;
  return press_;
}

Eigen::VectorXd Controller::step(const Motion& now, const Vec3& specific_force,
                                 const Sensed& sensed, double dt) {
  in_phase_ += dt;
  const Vec3 on_drone = -sensed.push * parameters_.probe_axis;
  const Vec3 contact = now.attitude * on_drone;
  const double pressing = contact.dot(normal_);
  const Vec3 tip = now.position + now.attitude * parameters_.tip;
  const bool in_contact = phase_ == Phase::kPress || phase_ == Phase::kSlide;

  // Whatever pushes the drone besides its rotors, its weight and the probe is wind, suction, the
  // grip of the pads or model error. The same goes for what turns it.
  const Eigen::VectorXd thrust = parameters_.thrust_coefficient * sensed.rotor_speed.cwiseAbs2();
  const Vec3 pushed =
      parameters_.mass * specific_force - now.attitude * (map_ * thrust).head<3>() - contact;
  // The load cell cannot feel the grip of the pads. The observer would take it for wind and give
  // way, so along the wall it learns more slowly while the probe touches.
  const double learned = 1 - std::exp(-2 * kPi * parameters_.observer_cutoff * dt);
  const Vec3 surprise = pushed - disturbance_;
  const Vec3 into_wall = surprise.dot(normal_) * normal_;
  disturbance_ +=
      learned * (into_wall + (in_contact ? parameters_.grip_trust : 1) * (surprise - into_wall));

  const Vec3 turned = parameters_.inertia * (now.spin - spin_before_) / dt +
                      now.spin.cross(parameters_.inertia * now.spin) - (map_ * thrust).tail<3>() -
                      parameters_.tip.cross(on_drone);
  spin_before_ = now.spin;
  torque_disturbance_ +=
      (1 - std::exp(-2 * kPi * parameters_.torque_cutoff * dt)) * (turned - torque_disturbance_);

  // Where the probe should be, and when to move on.
  const Vec3 place = drawing_.surface(
      task_.along + (task_.slide_along ? std::copysign(slid_, task_.slide_along) : 0),
      task_.up + (task_.slide_up ? std::copysign(slid_, task_.slide_up) : 0));
  const Vec3 drawn_normal = drawing_.normal(place);
  Vec3 wanted_velocity = Vec3::Zero();
  switch (phase_) {
    case Phase::kTravel:
    case Phase::kRetreat:
    case Phase::kDone: {
      if (phase_ == Phase::kTravel) {
        normal_ = (normal_ + dt / kNormalTime * (drawn_normal - normal_)).normalized();
      }
      const Vec3 goal = place + parameters_.standoff * drawn_normal;
      const Vec3 left = goal - tip_reference_;
      const double speed =
          std::min(parameters_.cruise_speed,
                   std::sqrt(2 * 0.7 * parameters_.cruise_acceleration * left.norm()));
      wanted_velocity = left.norm() > 1e-4 ? Vec3(left.normalized() * speed) : Vec3::Zero();
      const bool there =
          left.norm() < 0.01 && (tip - goal).norm() < 0.06 && now.velocity.norm() < 0.12;
      if (phase_ == Phase::kTravel && there && in_phase_ > 0.5) {
        enter(Phase::kApproach);
      }
      if (phase_ == Phase::kRetreat && there) {
        enter(Phase::kDone);
      }
      break;
    }
    case Phase::kApproach: {
      const double speed = std::clamp(parameters_.touch_speed + kSlowDown * (gap_ - kSlowFrom),
                                      std::min(parameters_.touch_speed, parameters_.approach_speed),
                                      parameters_.approach_speed);
      advance_ = std::min(advance_ + speed * dt, parameters_.standoff + kDeepest);
      wanted_velocity =
          advance_ < parameters_.standoff + kDeepest ? Vec3(-speed * drawn_normal) : Vec3::Zero();
      touching_ = sensed.slide > kTouch ? touching_ + dt : 0;
      if (touching_ >= kTouchTime) {
        tip_reference_ = place + (tip - place).dot(drawn_normal) * drawn_normal;
        enter(Phase::kPress);
      } else if (in_phase_ > 15) {
        retry();
      }
      break;
    }
    case Phase::kPress: {
      force_target_ = std::min(parameters_.force, force_target_ + parameters_.force / kRamp * dt);
      const bool good = force_target_ >= parameters_.force &&
                        std::abs(pressing - parameters_.force) <
                            (in_phase_ < kStrictTime ? kStrict : kLoose) *
                                parameters_.force_tolerance * parameters_.force;
      steady_ = good ? steady_ + dt : 0;
      if (steady_ >= parameters_.hold) {
        reading_ = true;
        enter(task_.slide_along || task_.slide_up ? Phase::kSlide : Phase::kRetreat);
        force_target_ = parameters_.force;
      } else if (in_phase_ > parameters_.hold_limit) {
        retry();
      }
      break;
    }
    case Phase::kSlide: {
      force_target_ +=
          limited(parameters_.slide_force - force_target_, parameters_.force / kRamp * dt);
      if (in_phase_ > 0.5) {
        const double length = std::hypot(task_.slide_along, task_.slide_up);
        slid_ = std::min(slid_ + parameters_.slide_speed * dt, length);
        if (slid_ < length) {
          wanted_velocity = parameters_.slide_speed *
                            (Vec3::UnitY() * task_.slide_along -
                             drawn_normal.cross(Vec3::UnitY()) * task_.slide_up) /
                            length;
        } else {
          enter(Phase::kRetreat);
        }
      }
      break;
    }
  }
  if (in_contact) {
    apart_ = sensed.slide < kTouch ? apart_ + dt : 0;
    if (apart_ > kApartTime) {
      ++contacts_lost_;
      if ((tip - place).dot(drawn_normal) < kNearby) {
        enter(Phase::kApproach);
        advance_ = parameters_.standoff - kNearby;
        tip_reference_ = place + kNearby * drawn_normal;
      } else {
        // Thrown further off, it starts over from the standoff, so that it does not fly back into
        // the wall at speed.
        tip_reference_ = tip;
        tip_velocity_ = now.velocity;
        enter(Phase::kTravel);
      }
    }
  }
  const Vec3 change =
      limited(Vec3(wanted_velocity - tip_velocity_), parameters_.cruise_acceleration * dt);
  tip_velocity_ += change;
  tip_reference_ += dt * tip_velocity_;
  if (in_contact) {
    tip_reference_ +=
        (place - tip_reference_) - (place - tip_reference_).dot(drawn_normal) * drawn_normal;
  }

  // Force to ask for, in world axes. Along the wall's normal, contact replaces position control.
  const Mat3 square_on = facing(normal_);
  Vec3 arm = square_on * parameters_.tip;
  Vec3 arm_velocity = Vec3::Zero();
  if (!parameters_.tilted_rotors) {
    // It leans as it must, so the probe moves with the lean. Its heading still has to be square to
    // the wall, or it would swing sideways around the probe without noticing.
    arm = leaning(now.attitude.col(2)) * parameters_.tip;
    arm_velocity = now.attitude * Vec3(now.spin.x(), now.spin.y(), 0).cross(parameters_.tip);
  }
  const double w = parameters_.position_bandwidth;
  Vec3 acceleration = w * w * limited(Vec3(tip_reference_ - arm - now.position), 0.4) +
                      2 * parameters_.damping * w * (tip_velocity_ - arm_velocity - now.velocity) +
                      change / dt;
  if (in_contact || phase_ == Phase::kPress) {
    acceleration -= acceleration.dot(normal_) * normal_;
  }
  Vec3 force = parameters_.mass * (acceleration + Vec3(0, 0, kGravity));
  if (parameters_.estimate_disturbance) {
    force -= disturbance_;
  }
  if (phase_ == Phase::kPress || phase_ == Phase::kSlide) {
    force -= pressCommand(pressing, -now.velocity.dot(normal_), sensed.slide, dt) * normal_;
  }

  // Attitude: chosen freely with tilted rotors, dictated by the force without them.
  Mat3 wanted = square_on;
  if (!parameters_.tilted_rotors) {
    Vec3 up = force.normalized();
    if (const double lean = std::acos(std::clamp(up.z(), -1.0, 1.0)); lean > kMostLean) {
      up = rotationBy(Vec3::UnitZ().cross(up).normalized() * kMostLean) * Vec3::UnitZ();
    }
    wanted = leaning(up);
  }
  const double a = parameters_.attitude_bandwidth;
  const Vec3 off = turnBetween(now.attitude, wanted);
  torque_integral_ += dt * parameters_.attitude_integral * a * a * off;
  for (int i = 0; i < 3; ++i) {
    torque_integral_(i) = limited(torque_integral_(i), 12);
  }
  Wrench wrench;
  wrench.head<3>() = parameters_.tilted_rotors ? Vec3(now.attitude.transpose() * force)
                                               : Vec3(0, 0, force.dot(now.attitude.col(2)));
  wrench.tail<3>() = parameters_.inertia *
                         (a * a * off - 2 * parameters_.damping * a * now.spin + torque_integral_) +
                     now.spin.cross(parameters_.inertia * now.spin) -
                     parameters_.tip.cross(on_drone) - torque_disturbance_;

  const Eigen::VectorXd speeds =
      (allocate(parameters_, map_, wrench) / parameters_.thrust_coefficient).cwiseSqrt();
  const double lead = parameters_.lead_motors ? kMotorLead : 1;
  return (sensed.rotor_speed + lead * (speeds - sensed.rotor_speed))
      .cwiseMax(parameters_.least_speed)
      .cwiseMin(parameters_.most_speed);
}

}  // namespace drone
