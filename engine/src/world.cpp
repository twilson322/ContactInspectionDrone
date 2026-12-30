#include "drone/world.hpp"

#include <cmath>

namespace drone {

double Wall::distance(const Vec3& point) const {
  if (pipe_radius > 0) {
    return std::hypot(point.x() - pipe_radius, point.z()) - pipe_radius;
  }
  return -(point.x() * std::cos(lean) + point.z() * std::sin(lean));
}

Vec3 Wall::normal(const Vec3& point) const {
  if (pipe_radius > 0) {
    return Vec3(point.x() - pipe_radius, 0, point.z()).normalized();
  }
  return Vec3(-std::cos(lean), 0, -std::sin(lean));
}

Vec3 Wall::surface(double along, double up) const {
  if (pipe_radius > 0) {
    const double angle = up / pipe_radius;
    return Vec3(pipe_radius * (1 - std::cos(angle)), along, pipe_radius * std::sin(angle));
  }
  return Vec3(-up * std::sin(lean), along, up * std::cos(lean));
}

namespace {
constexpr double kLongScale = 60, kVerticalScale = 10;  // m, turbulence lengths near 10 m height
}

Wind::Wind(const Parameters& parameters, unsigned seed)
    : mean_(parameters.mean_wind * std::sin(parameters.wind_direction),
            parameters.mean_wind * std::cos(parameters.wind_direction), 0),
      speed_(std::max(parameters.mean_wind, 1.0)),
      gust_(parameters.gust),
      random_(seed) {
  for (int i = 0; i < 4000; ++i) {
    step(0.05);  // start in the middle of the turbulence
  }
}

Vec3 Wind::step(double dt) {
  const double noise = 1 / std::sqrt(dt);
  auto& s = state_;
  const double along_time = kLongScale / speed_;
  s[0] += dt * (-s[0] / along_time + gust_ * std::sqrt(2 / along_time) * noise * normal_(random_));
  const auto second_order = [&](double& x, double& rate, double time) {
    const double push = noise * normal_(random_);
    rate += dt * (-x / (time * time) - 2 * rate / time + push);
    x += dt * rate;
    return gust_ * std::sqrt(time) * (x / (time * time) + std::sqrt(3.0) / time * rate);
  };
  const double across = second_order(s[1], s[2], kLongScale / speed_);
  const double vertical = second_order(s[3], s[4], kVerticalScale / speed_);
  const Vec3 ahead = mean_.norm() > 1e-6 ? mean_.normalized() : Vec3::UnitY();
  return mean_ + s[0] * ahead + across * Vec3::UnitZ().cross(ahead) + vertical * Vec3::UnitZ();
}

ContactForce ProbePad::step(const Parameters& parameters, const Wall& wall, const Vec3& position,
                            const Mat3& attitude, const Vec3& velocity, const Vec3& spin,
                            double dt) {
  const double pad_stiffness = parameters.pad_stiffness / 4;
  const Vec3 facing = -wall.normal(position + attitude * parameters.tip);
  const Mat3 pad =
      parameters.tilted_rotors
          ? attitude
          : Mat3(Eigen::Quaterniond::FromTwoVectors(attitude * parameters.probe_axis, facing) *
                 attitude);
  std::array<Vec3, 4> arms;
  std::array<double, 4> depths;
  for (size_t i = 0; i < 4; ++i) {
    const double angle = kPi / 4 + double(i) * kPi / 2;
    arms[i] = attitude * parameters.tip +
              pad * (parameters.pad_radius * Vec3(0, std::cos(angle), std::sin(angle)));
    depths[i] = -wall.distance(position + arms[i]);
  }

  // The nose is light, so the pads and its spring always balance. Both sides change steadily with
  // the slide, so halving finds where they meet.
  const auto pads = [&](double slide) {
    double sum = 0;
    for (const double depth : depths) {
      sum += pad_stiffness * std::max(0.0, depth - slide);
    }
    return sum;
  };
  const auto holder = [&](double slide) {
    const double speed = (slide - slide_) / dt;
    return parameters.preload + parameters.probe_stiffness * slide +
           parameters.probe_damping * speed +
           parameters.bearing_friction * std::tanh(speed / 0.002);
  };
  double low = 0;
  double high = parameters.travel;
  if (pads(low) <= holder(low)) {
    high = low;
  } else if (pads(high) >= holder(high)) {
    low = high;
  }
  while (high - low > 1e-10) {
    const double middle = (low + high) / 2;
    (pads(middle) > holder(middle) ? low : high) = middle;
  }
  slide_ = (low + high) / 2;

  ContactForce out;
  out.slide = slide_;
  out.spring = parameters.preload + parameters.probe_stiffness * slide_;
  for (size_t i = 0; i < 4; ++i) {
    const double press = pad_stiffness * (depths[i] - slide_);
    Vec3& stretch = stretch_[i];
    if (press <= 0) {
      stretch.setZero();
      continue;
    }
    const Vec3 moving = velocity + spin.cross(arms[i]);
    const Vec3 out_of_wall = wall.normal(position + arms[i]);
    const Vec3 sliding = moving - moving.dot(out_of_wall) * out_of_wall;
    stretch += dt * sliding;
    stretch -= stretch.dot(out_of_wall) * out_of_wall;
    Vec3 grip = -parameters.side_stiffness / 4 * stretch - parameters.side_damping / 4 * sliding;
    if (const double limit = parameters.friction * press; grip.norm() > limit) {
      grip *= limit / grip.norm();
      stretch = -(grip + parameters.side_damping / 4 * sliding) / (parameters.side_stiffness / 4);
    }
    const Vec3 force = press * out_of_wall + grip;
    out.force += force;
    out.torque += arms[i].cross(force);
    out.normal += press;
  }
  return out;
}

}  // namespace drone
