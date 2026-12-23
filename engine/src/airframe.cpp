#include "drone/airframe.hpp"

#include <cmath>

namespace drone {

double leastThrust(const Parameters& p) { return p.thrust_coefficient * p.least_speed * p.least_speed; }
double mostThrust(const Parameters& p) { return p.thrust_coefficient * p.most_speed * p.most_speed; }

RotorMap rotorMap(const Parameters& p) {
  RotorMap map(6, p.rotors);
  for (int i = 0; i < p.rotors; ++i) {
    const double angle = 2 * kPi * (i + 0.5) / p.rotors;
    const double turn = i % 2 ? -1 : 1;
    const Vec3 radial(std::cos(angle), std::sin(angle), 0);
    const Vec3 thrust = std::cos(p.cant) * Vec3::UnitZ() + turn * std::sin(p.cant) * radial.cross(Vec3::UnitZ());
    map.col(i) << thrust, (p.arm * radial).cross(thrust) - turn * p.drag_ratio * thrust;
  }
  return map;
}

namespace {
// Minimizes |A x - b|^2 for x between two limits, by an active set: variables at a limit stay there until the
// gradient pulls them back inside.
Eigen::VectorXd boundedLeastSquares(const Eigen::MatrixXd& A, const Eigen::VectorXd& b, double low, double high) {
  const int n = int(A.cols());
  const Eigen::MatrixXd H = A.transpose() * A;
  const Eigen::VectorXd g = A.transpose() * b;
  Eigen::VectorXd x = Eigen::VectorXd::Constant(n, (low + high) / 2);
  std::vector<int> bound(size_t(n), 0);  // -1 at the low limit, 1 at the high one
  for (int pass = 0; pass < 8 * n; ++pass) {
    std::vector<int> open;
    for (int i = 0; i < n; ++i) if (!bound[size_t(i)]) open.push_back(i);
    const int m = int(open.size());
    Eigen::VectorXd target = x;
    if (m) {
      Eigen::MatrixXd Hf(m, m);
      Eigen::VectorXd rhs(m);
      for (int r = 0; r < m; ++r) {
        rhs(r) = g(open[size_t(r)]);
        for (int i = 0; i < n; ++i) if (bound[size_t(i)]) rhs(r) -= H(open[size_t(r)], i) * x(i);
        for (int c = 0; c < m; ++c) Hf(r, c) = H(open[size_t(r)], open[size_t(c)]);
      }
      const Eigen::VectorXd xf = Hf.ldlt().solve(rhs);
      for (int r = 0; r < m; ++r) target(open[size_t(r)]) = xf(r);
    }
    // Walk toward the free optimum until the first limit.
    double step = 1;
    int hit = -1;
    for (const int i : open) {
      const double move = target(i) - x(i);
      const double room = move > 0 ? high - x(i) : low - x(i);
      if (std::abs(move) > 1e-12 && room / move < step) step = std::max(0.0, room / move), hit = i;
    }
    x += step * (target - x);
    if (hit >= 0) {
      bound[size_t(hit)] = target(hit) > x(hit) ? 1 : -1;
      x(hit) = bound[size_t(hit)] > 0 ? high : low;
      continue;
    }
    const Eigen::VectorXd gradient = H * x - g;
    int release = -1;
    double worst = 1e-9;
    for (int i = 0; i < n; ++i)
      if (const double pull = bound[size_t(i)] * gradient(i); pull > worst) worst = pull, release = i;
    if (release < 0) break;
    bound[size_t(release)] = 0;
  }
  return x;
}
}  // namespace

Eigen::VectorXd allocate(const Parameters& p, const RotorMap& map, const Wrench& wanted) {
  static const Vec6 weight = (Vec6() << 1.0, 0.6, 1.5, 12, 12, 6).finished();
  constexpr double kEvenOut = 1e-3;  // decides between equally good answers when there are more rotors than needed
  const int n = p.rotors;
  Eigen::MatrixXd A(6 + n, n);
  Eigen::VectorXd b(6 + n);
  A << weight.asDiagonal() * map, kEvenOut * Eigen::MatrixXd::Identity(n, n);
  b << weight.cwiseProduct(wanted), Eigen::VectorXd::Constant(n, kEvenOut * wanted.head<3>().norm() / n);
  return boundedLeastSquares(A, b, leastThrust(p), mostThrust(p));
}

double pushLimit(const Parameters& p, double pitch, const Vec3& direction) {
  // Hovering, the thrusts must balance weight, the push and its moment: map * x = hover + s * push. With six
  // independent rotors x is a line in s, and the limits cut it. With four, only level hover without a push balances.
  const RotorMap map = rotorMap(p);
  const Mat3 world_from_body = Eigen::AngleAxisd(-pitch, Vec3::UnitY()).toRotationMatrix();
  Wrench hover = Wrench::Zero(), push;
  hover.head<3>() = world_from_body.transpose() * Vec3(0, 0, p.mass * kGravity);
  push.head<3>() = world_from_body.transpose() * direction.normalized();
  push.tail<3>() = p.tip.cross(push.head<3>());
  const auto solver = map.colPivHouseholderQr();
  const Eigen::VectorXd start = solver.solve(hover), slope = solver.solve(push);
  if ((map * start - hover).norm() > 1e-6) return -1;
  double low = 0, high = 1e9;
  for (int i = 0; i < p.rotors; ++i) {
    if (start(i) < leastThrust(p) - 1e-9 || start(i) > mostThrust(p) + 1e-9) return -1;
    if (slope(i) > 1e-12) high = std::min(high, (mostThrust(p) - start(i)) / slope(i));
    if (slope(i) < -1e-12) high = std::min(high, (leastThrust(p) - start(i)) / slope(i));
  }
  return (map * slope - push).norm() > 1e-6 ? low : high;
}

double hoverPower(const Parameters& p) {
  // Momentum theory: power grows with thrust to the power 1.5, and tilted rotors need 1/cos more thrust each.
  return std::pow(std::cos(p.cant), -1.5);
}

}  // namespace drone
