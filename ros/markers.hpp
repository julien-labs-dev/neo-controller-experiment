// SPDX-License-Identifier: MIT
#pragma once

#include "common.hpp"
#include <visualization_msgs/msg/marker_array.hpp>

namespace neo_ros {
using Markers = visualization_msgs::msg::MarkerArray;
using Marker = visualization_msgs::msg::Marker;

inline auto obstacle_color(std::size_t i) {
  constexpr float palette[][3] = {{1, .32f, .08f}, {.16f, .77f, 1},
                                  {1, .34f, .69f}, {1, .76f, .1f}};
  const auto &rgb = palette[i % 4];
  std_msgs::msg::ColorRGBA color;
  color.r = rgb[0];
  color.g = rgb[1];
  color.b = rgb[2];
  color.a = .79f;
  return color;
}

inline auto target_color() {
  std_msgs::msg::ColorRGBA color;
  color.r = .25f;
  color.g = 1;
  color.b = .44f;
  color.a = 1;
  return color;
}

inline Markers make_markers(const std_msgs::msg::Header &header, const neo::Model &model,
                            const neo::Joints &q, const neo::Scene &scene,
                            const neo::Pose &target) {
  Markers output;
  auto add = [&](int type, const neo::Vec3 &p, double diameter, bool scene_item = false) -> Marker & {
    const auto id = static_cast<int>(output.markers.size());
    auto &m = output.markers.emplace_back();
    m.header = header;
    m.ns = scene_item ? "Scene" : "Capsules";
    m.id = id;
    m.type = type;
    m.action = Marker::ADD;
    m.lifetime.nanosec = 350000000;
    m.pose.position = point(p);
    m.pose.orientation.w = 1.0;
    m.scale.x = m.scale.y = m.scale.z = diameter;
    m.color.r = .18f;
    m.color.g = .76f;
    m.color.b = .88f;
    m.color.a = .35f;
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
  for (std::size_t i = 0; i < scene.size(); ++i)
    add(Marker::SPHERE, scene[i].center, 2 * scene[i].radius, true).color = obstacle_color(i);
  add(Marker::SPHERE, target.position, .04, true).color = target_color();
  auto &goal = add(Marker::ARROW, target.position, .017, true);
  goal.scale.x = .09;
  goal.pose.orientation = quaternion(target.orientation);
  goal.color = target_color();
  return output;
}
} // namespace neo_ros
