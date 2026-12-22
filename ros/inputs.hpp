// SPDX-License-Identifier: MIT
#pragma once

#include "common.hpp"
#include <algorithm>
#include <builtin_interfaces/msg/time.hpp>
#include <cmath>
#include <cstdint>

namespace neo_ros {

/// Source time catches delayed DDS samples. Steady time catches a paused ROS clock.
class Stream {
public:
  void invalidate() { ready_ = false; }
  void accept(const builtin_interfaces::msg::Time &stamp, int64_t now) {
    ready_ = false;
    if (stamp.sec < 0 || stamp.nanosec >= 1000000000U)
      return;
    const auto source = static_cast<int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
    if (source <= 0 || source > now || source <= source_ns_)
      return;
    source_ns_ = source;
    receipt_ = Clock::now();
    ready_ = true;
  }
  bool fresh(int64_t now, Clock::time_point wall, Milliseconds timeout) const {
    return ready_ && wall - receipt_ <= timeout && now >= source_ns_ &&
           std::chrono::nanoseconds(now - source_ns_) <= timeout;
  }
  double age(int64_t now) const { return static_cast<double>(now - source_ns_) * 1e-9; }

private:
  bool ready_ = false;
  int64_t source_ns_ = 0;
  Clock::time_point receipt_{};
};

class Inputs {
public:
  explicit Inputs(const Options &options) : options_(options), q_(options.names.size()) {
    obstacles_.reserve(neo::max_spheres);
  }

  void read(const Feedback &msg, int64_t now) {
    state_.invalidate();
    if (msg.name.size() != msg.position.size() || msg.name.size() > 128)
      return;
    for (std::size_t i = 0; i < options_.names.size(); ++i) {
      auto it = std::find(msg.name.begin(), msg.name.end(), options_.names[i]);
      if (it == msg.name.end() || std::find(it + 1, msg.name.end(), *it) != msg.name.end())
        return;
      const double value = msg.position[static_cast<std::size_t>(it - msg.name.begin())];
      if (!std::isfinite(value))
        return;
      q_[static_cast<int>(i)] = value;
    }
    state_.accept(msg.header.stamp, now);
  }

  void read(const Target &msg, int64_t now) {
    goal_.invalidate();
    if (msg.header.frame_id != options_.frame)
      return;
    const auto &r = msg.pose.orientation;
    target_ = {vector(msg.pose.position), Eigen::Quaterniond(r.w, r.x, r.y, r.z)};
    if (!target_.position.allFinite() || !target_.orientation.coeffs().allFinite() ||
        std::abs(target_.orientation.squaredNorm() - 1) > 1e-6)
      return;
    goal_.accept(msg.header.stamp, now);
  }

  void read(const Scene &msg, int64_t now) {
    scene_.invalidate();
    if (msg.header.frame_id != options_.frame || msg.spheres.size() > neo::max_spheres)
      return;
    obstacles_.clear();
    for (const auto &s : msg.spheres) {
      neo::Sphere sphere{vector(s.center), s.radius, vector(s.velocity)};
      if (!sphere.center.allFinite() || !sphere.velocity.allFinite() || !std::isfinite(s.radius) ||
          s.radius <= 0)
        return;
      obstacles_.push_back(sphere);
    }
    scene_.accept(msg.header.stamp, now);
  }

  void reset() {
    state_ = Stream{};
    goal_ = Stream{};
    scene_ = Stream{};
  }

  const char *fault(int64_t now, Clock::time_point wall) const {
    if (!state_.fresh(now, wall, options_.timeout))
      return "invalid or stale joint state";
    if (!goal_.fresh(now, wall, options_.timeout))
      return "invalid or stale target";
    if (!scene_.fresh(now, wall, options_.timeout))
      return "invalid or stale scene";
    return nullptr;
  }

  const neo::Joints &positions() const { return q_; }
  const neo::Pose &target() const { return target_; }
  void predict(int64_t now, neo::Scene &out) const {
    out = obstacles_;
    for (auto &s : out)
      s.center += s.velocity * scene_.age(now);
  }

private:
  const Options &options_;
  Stream state_, goal_, scene_;
  neo::Joints q_;
  neo::Pose target_;
  neo::Scene obstacles_;
};
} // namespace neo_ros
