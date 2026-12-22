// SPDX-License-Identifier: MIT
#pragma once

#include <neo/controller.hpp>

#include <array>
#include <cmath>

namespace example {

inline constexpr double period = 0.01;
inline constexpr double degree = 3.14159265358979323846 / 180.0;

// The fixed reference matches the portfolio planner. The moving demo shares its start.
struct Scenario {
  neo::Joints start;
  neo::Pose target;
  neo::Vec3 anchor;
  double scale;
  bool moving;

  explicit Scenario(const neo::Model &model, bool sweep = false)
      : scale(model.scale()), moving(sweep) {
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

  static constexpr double cycle = 10.0;

  // A periodic sweep in joint space keeps the requested poses kinematically reachable.
  neo::Pose goal_at(const neo::Model &model, double t) const {
    if (!moving)
      return target;
    const double u = 360 * degree * t / cycle;
    const auto home = model.home();
    neo::Joints q = home + std::cos(u) * (home - start);
    q[1] += 4 * degree * std::sin(u);
    q[3] += 7 * degree * std::sin(2 * u);
    return model.evaluate(q).tool;
  }

  neo::Scene dynamic_scene(double t, double dt = period) const {
    // Four staggered orbits near the home flange, in units of arm scale.
    const auto centers = [](double time) {
      const double u = 360 * degree * time / cycle;
      return std::array<neo::Vec3, 4>{
          {{.03 + .045 * std::cos(2 * u), .105 * std::sin(2 * u), -.04 + .035 * std::sin(2 * u)},
           {-.11, .27 + .05 * std::sin(2 * u - 1), -.155 * std::cos(2 * u - 1)},
           {-.11 + .04 * std::sin(2 * u + .5), -.28, -.165 * std::cos(2 * u + .5)},
           {.09 + .04 * std::cos(u), .23 * std::sin(u), -.20}}};
    };
    constexpr double radii[] = {.064, .054, .054, .055};
    const auto p = centers(t), next = centers(t + dt);
    neo::Scene scene;
    scene.reserve(p.size());
    for (std::size_t i = 0; i < p.size(); ++i)
      scene.push_back({anchor + scale * p[i], scale * radii[i], scale * (next[i] - p[i]) / dt});
    return scene;
  }

  neo::Scene at(double t, double dt = period) const {
    if (moving)
      return dynamic_scene(t, dt);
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
