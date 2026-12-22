// SPDX-License-Identifier: MIT
#include "detail.hpp"

#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace neo {

Model::Model(std::vector<Joint> joints) : joints_(std::move(joints)) {
  if (joints_.size() < 6 || joints_.size() > max_dof)
    throw std::invalid_argument("Expected a chain of 6 to 9 revolute joints");
  std::array<double, max_dof> lengths{};
  for (int i = 0; i < dof(); ++i) {
    const auto &j = joints_[i];
    for (double value : {j.a, j.d, j.alpha, j.lower, j.upper, j.speed, j.home, j.radius}) {
      if (!std::isfinite(value))
        throw std::invalid_argument("Non-finite joint parameter");
    }
    if (j.lower >= j.upper || j.home < j.lower || j.home > j.upper || j.speed <= 0.0 ||
        j.radius <= 0.0)
      throw std::invalid_argument("Invalid joint limits, home, speed or radius");
    lengths[i] = std::hypot(j.a, j.d);
    scale_ += lengths[i];
  }
  scale_ *= 0.81;
  if (!std::isfinite(scale_) || scale_ < 1e-6)
    throw std::invalid_argument("Degenerate arm scale");

  // Origins inside one wrist housing cannot be separated by a joint motion.
  for (int i = 0; i < dof(); ++i) {
    double separation = 0;
    for (int j = i + 2; j < dof(); ++j) {
      separation += lengths[j - 1];
      const bool shared = separation <= joints_[i].radius + joints_[j].radius + .015 * scale_;
      if (shared && (dof() > 6 || i != 1 || j != 3))
        continue;
      pairs_.push_back({i, j, shared ? .15 * scale_ : 0.0});
    }
  }
}

Joints Model::home() const {
  Joints q(dof());
  for (int i = 0; i < dof(); ++i)
    q[i] = joints_[i].home;
  return q;
}

bool Model::within_limits(const Joints &q, double tolerance) const {
  if (q.size() != dof() || !q.allFinite() || !std::isfinite(tolerance) || tolerance < 0)
    return false;
  for (int i = 0; i < dof(); ++i)
    if (q[i] < joints_[i].lower - tolerance || q[i] > joints_[i].upper + tolerance)
      return false;
  return true;
}

Kinematics Model::evaluate(const Joints &q) const {
  if (q.size() != dof() || !q.allFinite())
    throw std::invalid_argument("Invalid joint vector");
  Kinematics fk;
  fk.jacobian.resize(6, dof());
  for (int i = dof() + 1; i <= max_dof; ++i)
    fk.origins[i].setZero();
  fk.origins[0].setZero();
  Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
  for (int i = 0; i < dof(); ++i) {
    const auto &j = joints_[i];
    const double c = std::cos(q[i]), s = std::sin(q[i]);
    const double ca = std::cos(j.alpha), sa = std::sin(j.alpha);
    const Vec3 axis = rotation.col(2);
    const Vec3 x = c * rotation.col(0) + s * rotation.col(1);
    const Vec3 y = c * rotation.col(1) - s * rotation.col(0);
    fk.origins[i + 1] = fk.origins[i] + j.a * x + j.d * axis;
    fk.jacobian.col(i).tail<3>() = axis;
    rotation.col(0) = x;
    rotation.col(1) = ca * y + sa * axis;
    rotation.col(2) = ca * axis - sa * y;
  }
  fk.tool.position = fk.origins[dof()];
  fk.tool.orientation = Eigen::Quaterniond(rotation).normalized();
  for (int i = 0; i < dof(); ++i)
    fk.jacobian.col(i).head<3>() =
        fk.jacobian.col(i).tail<3>().cross(fk.tool.position - fk.origins[i]);
  return fk;
}

double manipulability(const Jacobian &jacobian) {
  if (jacobian.cols() < 6 || !jacobian.allFinite())
    throw std::invalid_argument("Expected a finite 6 x n Jacobian, n >= 6");
  using Gram = Eigen::Matrix<double, 6, 6>;
  const Gram gram = jacobian * jacobian.transpose();
  const Eigen::LDLT<Gram> factor(gram);
  if (factor.info() != Eigen::Success || factor.vectorD().minCoeff() < 1e-14)
    return 0.0;
  return std::sqrt(factor.vectorD().prod());
}

bool detail::valid_pose(const Pose &pose) {
  return pose.position.allFinite() && pose.orientation.coeffs().allFinite() &&
         std::abs(pose.orientation.squaredNorm() - 1.0) <= 1e-6;
}

Twist pose_error(const Pose &target, const Pose &current) {
  if (!detail::valid_pose(target) || !detail::valid_pose(current))
    throw std::invalid_argument("Expected finite poses and unit quaternions");
  const Eigen::AngleAxisd diff((target.orientation * current.orientation.conjugate()).normalized());
  Twist error;
  error.head<3>() = target.position - current.position;
  error.tail<3>() = diff.angle() * diff.axis();
  return error;
}

} // namespace neo
