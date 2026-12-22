// SPDX-License-Identifier: MIT
#pragma once

#include <Eigen/Geometry>
#include <array>
#include <string_view>
#include <vector>

namespace neo {

inline constexpr int max_dof = 9;
inline constexpr int max_spheres = 8;
using Vec3 = Eigen::Vector3d;
using Twist = Eigen::Matrix<double, 6, 1>;
using Joints = Eigen::Matrix<double, Eigen::Dynamic, 1, 0, max_dof, 1>;
using Jacobian = Eigen::Matrix<double, 6, Eigen::Dynamic, 0, 6, max_dof>;

/// Flange pose in the base frame. The rotation maps tool coordinates into the base.
struct Pose {
  Vec3 position = Vec3::Zero();
  Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
};

/// Constant velocity over the upcoming sample, expressed in the base frame.
struct Sphere {
  Vec3 center = Vec3::Zero();   ///< m
  double radius = 0.0;          ///< m
  Vec3 velocity = Vec3::Zero(); ///< m/s
};
using Scene = std::vector<Sphere>;

/// Standard DH convention: Rz(q) Tz(d) Tx(a) Rx(alpha). All joints are revolute.
struct Joint {
  double a, d, alpha;  ///< m, m, rad
  double lower, upper; ///< rad
  double speed;        ///< rad/s
  double home;         ///< rad
  double radius;       ///< collision capsule radius in m
};

struct Kinematics {
  Pose tool;
  Jacobian jacobian;                     ///< Base-frame linear velocity above angular velocity.
  std::array<Vec3, max_dof + 1> origins; ///< Entries 0 through jacobian.cols() are valid.
};

struct LinkPair {
  int first, second;
  double trim;
};

/// Immutable geometry. Construction validates sizes, finite parameters and limits.
class Model {
public:
  explicit Model(std::vector<Joint> joints);
  int dof() const noexcept { return static_cast<int>(joints_.size()); }
  const std::vector<Joint> &joints() const noexcept { return joints_; }
  const std::vector<LinkPair> &pairs() const noexcept { return pairs_; }
  /// Characteristic length used for distance thresholds, in metres.
  double scale() const noexcept { return scale_; }
  Joints home() const;
  /// The optional tolerance is an absolute angular tolerance, in radians.
  bool within_limits(const Joints &q, double tolerance = 0.0) const;
  /// Kinematics also accepts angles outside joint limits, e.g. for derivatives.
  Kinematics evaluate(const Joints &q) const;
  /// Smallest signed capsule, floor or sphere gap, in metres.
  double clearance(const Joints &q, const Scene &scene = {}) const;
  /// Minimum signed distance to the external spheres only. Requires a nonempty scene.
  double sphere_clearance(const Joints &q, const Scene &scene) const;

private:
  std::vector<Joint> joints_;
  std::vector<LinkPair> pairs_;
  double scale_ = 0.0;
};

/// Simulation presets. Throws std::invalid_argument on an unknown model.
Model make_model(std::string_view name);
/// sqrt(det(J J^T)) for the six-row Jacobian. Returns zero at rank loss.
double manipulability(const Jacobian &jacobian);
/// Translation and shortest rotation vector in base coordinates.
Twist pose_error(const Pose &target, const Pose &current);

} // namespace neo
