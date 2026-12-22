// SPDX-License-Identifier: MIT
#pragma once

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <neo/controller.hpp>
#include <neo_controller/msg/scene.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/header.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace neo_ros {
using Command = std_msgs::msg::Float64MultiArray;
using Feedback = sensor_msgs::msg::JointState;
using Target = geometry_msgs::msg::PoseStamped;
using Scene = neo_controller::msg::Scene;
using Clock = std::chrono::steady_clock;
using Milliseconds = std::chrono::milliseconds;

// Reject apparent runtime parameter changes that would leave the model or timer unchanged.
template <class T> T parameter(rclcpp::Node &node, const std::string &name, const T &value) {
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.read_only = true;
  return node.declare_parameter<T>(name, value, descriptor);
}

struct Options {
  std::string model;
  std::string frame;
  Milliseconds period;
  Milliseconds timeout;
  std::vector<std::string> names;

  explicit Options(rclcpp::Node &node)
      : model(parameter<std::string>(node, "model", "panda")),
        frame(parameter<std::string>(node, "base_frame", "base_link")),
        period(parameter<int64_t>(node, "period_ms", 10)),
        timeout(parameter<int64_t>(node, "timeout_ms", 100)) {
    if (frame.empty() || frame.front() == '/')
      throw std::invalid_argument("base_frame must be a non-empty relative frame");
    if (period.count() < 2 || period.count() > 100 || timeout < period * 2 ||
        timeout.count() > 1000)
      throw std::invalid_argument("Expected 2..100 ms period and 2 periods..1000 ms timeout");
    const auto arm = neo::make_model(model);
    for (int i = 1; i <= arm.dof(); ++i)
      names.push_back("joint_" + std::to_string(i));
    names = parameter(node, "joint_names", names);
    if (names.size() != arm.joints().size())
      throw std::invalid_argument("joint_names must match model DOF");
    for (const auto &name : names)
      if (name.empty() || std::count(names.begin(), names.end(), name) != 1)
        throw std::invalid_argument("Joint names must be non-empty and unique");
  }
};

inline geometry_msgs::msg::Point point(const neo::Vec3 &p) {
  geometry_msgs::msg::Point value;
  value.x = p.x();
  value.y = p.y();
  value.z = p.z();
  return value;
}

inline geometry_msgs::msg::Quaternion quaternion(const Eigen::Quaterniond &q) {
  geometry_msgs::msg::Quaternion value;
  value.x = q.x();
  value.y = q.y();
  value.z = q.z();
  value.w = q.w();
  return value;
}

template <class T> neo::Vec3 vector(const T &p) {
  return {p.x, p.y, p.z};
}
} // namespace neo_ros
