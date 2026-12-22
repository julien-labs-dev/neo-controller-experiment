// SPDX-License-Identifier: MIT
#pragma once

#include <neo/controller.hpp>

#include <cmath>

namespace example {

inline constexpr double period = 0.01;
inline constexpr double degree = 3.14159265358979323846 / 180.0;

// Same starting posture, target and spherical obstacles as the portfolio planner.
struct Scenario {
  neo::Joints start;
  neo::Pose target;
  neo::Vec3 anchor;
  double scale;

  explicit Scenario(const neo::Model &model) : scale(model.scale()) {
    const auto home = model.home();
    constexpr double offsets6[] = {68, 9, -14, 21, 17, 35};
    constexpr double offsets9[] = {55, 5, -8, 6, 6, -5, 13, 4, 8};
    neo::Joints offset(model.dof());
    for (int i = 0; i < model.dof(); ++i)
      offset[i] = (model.dof() == 6 ? offsets6[i] : offsets9[i]) * degree;
    start = home - offset;
    target = model.evaluate(home + offset).tool;
    anchor = model.evaluate(home).tool.position;
  }

  neo::Scene at(double t, double dt = period) const {
    // Match the exact next sampled position, as if supplied by a tracker.
    const auto y = [this](double time) { return -.06 * scale * std::sin(1.7 * time); };
    const double velocity = (y(t + dt) - y(t)) / dt;
    return {{anchor + neo::Vec3(0, y(t), 0), .083 * scale, {0, velocity, 0}},
            {{-.39 * scale, .24 * scale, .24 * scale}, .105 * scale, neo::Vec3::Zero()}};
  }
};

inline bool touches_obstacle_constraint(const neo::Report &r) {
  for (int i = 0; i < r.active_count; ++i)
    if (r.active[i].kind == neo::ConstraintKind::obstacle)
      return true;
  return false;
}

} // namespace example
