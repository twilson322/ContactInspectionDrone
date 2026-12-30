#include "drone/airframe.hpp"

#include <cmath>

namespace drone {

double leastThrust(const Parameters& parameters) {
  return parameters.thrust_coefficient * parameters.least_speed * parameters.least_speed;
}
double mostThrust(const Parameters& parameters) {
  return parameters.thrust_coefficient * parameters.most_speed * parameters.most_speed;
}

RotorMap rotorMap(const Parameters& parameters) {
  RotorMap map(6, parameters.rotors);
  for (int i = 0; i < parameters.rotors; ++i) {
    const double angle = 2 * kPi * (i + 0.5) / parameters.rotors;
    const double turn = i % 2 ? -1 : 1;
    const Vec3 radial(std::cos(angle), std::sin(angle), 0);
    const Vec3 thrust = std::cos(parameters.cant) * Vec3::UnitZ() +
                        turn * std::sin(parameters.cant) * radial.cross(Vec3::UnitZ());
    map.col(i) << thrust, (parameters.arm_center + parameters.arm * radial).cross(thrust) -
                              turn * parameters.drag_ratio * thrust;
  }
  return map;
}

namespace {
// Minimizes |A x - b|^2 for x between two limits, by an active set: variables at a limit stay there
// until the gradient pulls them back inside.
Eigen::VectorXd boundedLeastSquares(const Eigen::MatrixXd& matrix, const Eigen::VectorXd& target,
                                    double low, double high) {
  const int count = int(matrix.cols());
  const Eigen::MatrixXd normal_matrix = matrix.transpose() * matrix;
  const Eigen::VectorXd normal_target = matrix.transpose() * target;
  Eigen::VectorXd solution = Eigen::VectorXd::Constant(count, (low + high) / 2);
  std::vector<int> bound(size_t(count), 0);  // -1 at the low limit, 1 at the high one
  for (int pass = 0; pass < 8 * count; ++pass) {
    std::vector<int> open;
    for (int i = 0; i < count; ++i) {
      if (!bound[size_t(i)]) {
        open.push_back(i);
      }
    }
    const int free_count = int(open.size());
    Eigen::VectorXd proposal = solution;
    if (free_count) {
      Eigen::MatrixXd free_matrix(free_count, free_count);
      Eigen::VectorXd rhs(free_count);
      for (int row = 0; row < free_count; ++row) {
        rhs(row) = normal_target(open[size_t(row)]);
        for (int i = 0; i < count; ++i) {
          if (bound[size_t(i)]) {
            rhs(row) -= normal_matrix(open[size_t(row)], i) * solution(i);
          }
        }
        for (int column = 0; column < free_count; ++column) {
          free_matrix(row, column) = normal_matrix(open[size_t(row)], open[size_t(column)]);
        }
      }
      const Eigen::VectorXd free_solution = free_matrix.ldlt().solve(rhs);
      for (int row = 0; row < free_count; ++row) {
        proposal(open[size_t(row)]) = free_solution(row);
      }
    }
    // Walk toward the free optimum until the first limit.
    double step = 1;
    int hit = -1;
    for (const int i : open) {
      const double move = proposal(i) - solution(i);
      const double room = move > 0 ? high - solution(i) : low - solution(i);
      if (std::abs(move) > 1e-12 && room / move < step) {
        step = std::max(0.0, room / move);
        hit = i;
      }
    }
    solution += step * (proposal - solution);
    if (hit >= 0) {
      bound[size_t(hit)] = proposal(hit) > solution(hit) ? 1 : -1;
      solution(hit) = bound[size_t(hit)] > 0 ? high : low;
      continue;
    }
    const Eigen::VectorXd gradient = normal_matrix * solution - normal_target;
    int release = -1;
    double worst = 1e-9;
    for (int i = 0; i < count; ++i) {
      if (const double pull = bound[size_t(i)] * gradient(i); pull > worst) {
        worst = pull;
        release = i;
      }
    }
    if (release < 0) {
      break;
    }
    bound[size_t(release)] = 0;
  }
  return solution;
}
}  // namespace

Eigen::VectorXd allocate(const Parameters& parameters, const RotorMap& map, const Wrench& wanted) {
  static const Vec6 weight = (Vec6() << 1.0, 0.6, 1.5, 12, 12, 6).finished();
  constexpr double kEvenOut =
      1e-3;  // decides between equally good answers when there are more rotors than needed
  const int count = parameters.rotors;
  Eigen::MatrixXd matrix(6 + count, count);
  Eigen::VectorXd target(6 + count);
  matrix << weight.asDiagonal() * map, kEvenOut * Eigen::MatrixXd::Identity(count, count);
  target << weight.cwiseProduct(wanted),
      Eigen::VectorXd::Constant(count, kEvenOut * wanted.head<3>().norm() / count);
  return boundedLeastSquares(matrix, target, leastThrust(parameters), mostThrust(parameters));
}

double pushLimit(const Parameters& parameters, double pitch, const Vec3& direction) {
  // Hovering, the thrusts must balance weight, the push and its moment: map * x = hover + s * push.
  // With six independent rotors x is a line in s, and the limits cut it. With four, only level
  // hover without a push balances.
  const RotorMap map = rotorMap(parameters);
  const Mat3 world_from_body = Eigen::AngleAxisd(-pitch, Vec3::UnitY()).toRotationMatrix();
  Wrench hover = Wrench::Zero();
  Wrench push;
  hover.head<3>() = world_from_body.transpose() * Vec3(0, 0, parameters.mass * kGravity);
  push.head<3>() = world_from_body.transpose() * direction.normalized();
  push.tail<3>() = parameters.tip.cross(push.head<3>());
  const auto solver = map.colPivHouseholderQr();
  const Eigen::VectorXd start = solver.solve(hover);
  const Eigen::VectorXd slope = solver.solve(push);
  if ((map * start - hover).norm() > 1e-6) {
    return -1;
  }
  double low = 0;
  double high = 1e9;
  for (int i = 0; i < parameters.rotors; ++i) {
    if (start(i) < leastThrust(parameters) - 1e-9 || start(i) > mostThrust(parameters) + 1e-9) {
      return -1;
    }
    if (slope(i) > 1e-12) {
      high = std::min(high, (mostThrust(parameters) - start(i)) / slope(i));
    }
    if (slope(i) < -1e-12) {
      high = std::min(high, (leastThrust(parameters) - start(i)) / slope(i));
    }
  }
  return (map * slope - push).norm() > 1e-6 ? low : high;
}

double motorPower(double thrust) {
  // Fits the maker's table for 2 to 13 N within 5 percent.
  return 8.3 * std::pow(std::max(thrust, 0.0), 1.4);
}

double hoverPower(const Parameters& parameters) {
  // Momentum theory: power grows with thrust to the power 1.5, and tilted rotors need 1/cos more
  // thrust each.
  return std::pow(std::cos(parameters.cant), -1.5);
}

}  // namespace drone
