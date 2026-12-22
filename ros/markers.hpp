// SPDX-License-Identifier: MIT
#pragma once

#include "common.hpp"
#include <visualization_msgs/msg/marker_array.hpp>

namespace neo_ros {
using Markers = visualization_msgs::msg::MarkerArray;
using Marker = visualization_msgs::msg::Marker;

inline Markers make_markers(const std_msgs::msg::Header &header, const neo::Model &model,
                            const neo::Joints &q, const neo::Scene &scene,
                            const neo::Pose &target) {
  Markers output;
  auto add = [&](int type, const neo::Vec3 &p, double diameter, bool obstacle = false) -> Marker & {
    const auto id = static_cast<int>(output.markers.size());
    auto &m = output.markers.emplace_back();
    m.header = header;
    m.ns = obstacle || type == Marker::ARROW ? "Scene" : "Capsules";
    m.id = id;
    m.type = type;
    m.action = Marker::ADD;
    m.lifetime.nanosec = 350000000;
    m.pose.position = point(p);
    m.pose.orientation.w = 1.0;
    m.scale.x = m.scale.y = m.scale.z = diameter;
    m.color.r = obstacle ? 1.0f : .18f;
    m.color.g = obstacle ? .36f : .76f;
    m.color.b = obstacle ? .16f : .88f;
    m.color.a = obstacle ? .58f : .35f;
    return m;
  };
  const auto fk = model.evaluate(q);
  for (int i = 0; i < model.dof(); ++i) {
    const auto &a = fk.origins[i], &b = fk.origins[i + 1];
    const double diameter = 2 * model.joints()[i].radius;
    const neo::Vec3 link = b - a;
    if (link.norm() > 1e-8) {
      auto &body = add(Marker::CYLINDER, (a + b) * .5, diameter);
      // RViz cylinders point along local Z. Roll is immaterial for a circular section.
      const double radius = std::hypot(link.x(), link.y());
      const double yaw = radius > 0 ? std::atan2(link.y(), link.x()) : 0;
      body.pose.orientation = quaternion(
          Eigen::AngleAxisd(yaw, neo::Vec3::UnitZ()) *
          Eigen::AngleAxisd(std::atan2(radius, link.z()), neo::Vec3::UnitY()));
      body.scale.z = link.norm();
    }
    add(Marker::SPHERE, a, diameter);
    add(Marker::SPHERE, b, diameter);
  }
  for (const auto &s : scene)
    add(Marker::SPHERE, s.center, 2 * s.radius, true);
  auto &goal = add(Marker::ARROW, target.position, .025);
  goal.scale.x = .12;
  goal.pose.orientation = quaternion(target.orientation);
  goal.color.g = 1;
  goal.color.b = .3f;
  goal.color.a = 1;
  return output;
}
} // namespace neo_ros
