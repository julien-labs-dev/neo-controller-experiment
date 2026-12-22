// SPDX-License-Identifier: MIT
#pragma once

#include "neo/controller.hpp"

namespace neo::detail {

constexpr int max_gaps = max_dof * max_spheres + max_dof - 1 + (max_dof - 1) * (max_dof - 2) / 2;
constexpr int max_rows = 2 * max_dof + 12 + max_gaps;
using Matrix = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, 0, max_dof, max_dof>;

struct Inequality {
  Joints a;
  double b = 0.0;
  Constraint tag;
};

struct Problem {
  Matrix h;
  Joints f;
  std::array<Inequality, max_rows> rows;
  int count = 0;

  void add(const Joints &a, double b, Constraint tag = {});
};

struct Solution {
  Status status = Status::numerical_error;
  Joints x;
  std::array<int, max_dof> active{};
  Joints multipliers;
  int iterations = 0;
  double kkt = 0.0;
};

Solution solve(const Problem &problem);

bool valid_scene(const Scene &scene);
bool valid_pose(const Pose &pose);
double segment_distance(const Vec3 &a, const Vec3 &b, const Vec3 &c, const Vec3 &d);

// The order of these distances must be independent of configuration and velocity.
struct Gaps {
  std::array<double, max_gaps> values{};
  int count = 0;
  double minimum() const;
};

Gaps gaps(const Model &model, const Kinematics &fk, const Scene &scene, double seconds = 0.0);
Constraint gap_tag(const Model &model, int spheres, int gap);

} // namespace neo::detail
