// SPDX-License-Identifier: MIT
#include "scenario.hpp"
#include "markers.hpp"

#include <memory>
#include <std_msgs/msg/empty.hpp>

namespace neo_ros {
class ScenarioNode final : public rclcpp::Node {
public:
  ScenarioNode()
      : Node("neo_scenario"), options_(*this), model_(neo::make_model(options_.model)),
        world_(model_, parameter(*this, "moving", true)), q_(world_.start),
        velocity_(neo::Joints::Zero(model_.dof())) {
    targets_ = create_publisher<Target>("target_pose", 1);
    scenes_ = create_publisher<Scene>("obstacles", 1);
    if (parameter(*this, "simulate_feedback", true))
      states_ = create_publisher<Feedback>("joint_states", 1);
    commands_ = create_subscription<Command>("velocity_controller/commands", 1,
                                             [this](Command::ConstSharedPtr msg) { read(*msg); });
    paused_ = parameter(*this, "start_paused", false);
    if (paused_)
      start_ = create_subscription<std_msgs::msg::Empty>(
          "start", 1, [this](std_msgs::msg::Empty::ConstSharedPtr) { paused_ = false; });
    paths_ = create_publisher<Markers>("paths", rclcpp::QoS(1).transient_local());
    paths_->publish(paths());
    timer_ = create_wall_timer(options_.period, [this] { tick(); });
  }

private:
  // Sample the same functions as the live publishers. Only RViz sees future points.
  Markers paths() const {
    Markers output;
    const auto count = world_.at(0).size();
    output.markers.resize(count + 1);
    for (std::size_t i = 0; i <= count; ++i) {
      auto &line = output.markers[i];
      line.header.frame_id = options_.frame;
      line.ns = i == count ? "Target" : "Obstacles";
      line.id = static_cast<int>(i);
      line.type = Marker::LINE_STRIP;
      line.action = Marker::ADD;
      line.pose.orientation.w = 1;
      line.scale.x = i == count ? .005 : .0035;
      line.color = i == count ? target_color() : obstacle_color(i);
      line.color.a = .75f;
    }
    for (int k = 0; k <= 160; ++k) {
      const double t = (world_.moving ? world_.cycle : 360 * example::degree / 1.7) * k / 160;
      const auto scene = world_.at(t);
      for (std::size_t i = 0; i < count; ++i)
        output.markers[i].points.push_back(point(scene[i].center));
      output.markers.back().points.push_back(point(world_.goal_at(model_, t).position));
    }
    if (!world_.moving)
      output.markers.resize(1); // Only the first sphere moves in the fixed comparison.
    return output;
  }

  void read(const Command &msg) {
    velocity_.setZero();
    if (msg.data.size() != options_.names.size())
      return;
    for (std::size_t i = 0; i < msg.data.size(); ++i)
      if (!std::isfinite(msg.data[i]) || std::abs(msg.data[i]) > model_.joints()[i].speed + 1e-8)
        return;
    std::copy(msg.data.begin(), msg.data.end(), velocity_.begin());
    received_ = Clock::now();
    started_ = started_ || velocity_.norm() > 1e-6;
  }

  void tick() {
    std_msgs::msg::Header header;
    header.stamp = now();
    header.frame_id = options_.frame;
    const double dt = std::chrono::duration<double>(options_.period).count();
    if (states_) {
      if (Clock::now() - received_ > options_.timeout)
        velocity_.setZero();
      if (model_.within_limits(q_ + velocity_ * dt))
        q_ += velocity_ * dt;
      Feedback state;
      state.header = header;
      state.name = options_.names;
      state.position.assign(q_.begin(), q_.end());
      states_->publish(state);
    }
    if (paused_)
      return;

    const auto pose = world_.goal_at(model_, elapsed_);
    Target goal;
    goal.header = header;
    goal.pose.position = point(pose.position);
    goal.pose.orientation = quaternion(pose.orientation);
    targets_->publish(goal);

    Scene scene;
    scene.header = header;
    for (const auto &s : world_.at(elapsed_, dt)) {
      auto &item = scene.spheres.emplace_back();
      item.center = point(s.center);
      item.radius = s.radius;
      item.velocity.x = s.velocity.x();
      item.velocity.y = s.velocity.y();
      item.velocity.z = s.velocity.z();
    }
    scenes_->publish(scene);
    if (started_)
      elapsed_ += dt;
  }
  Options options_;
  neo::Model model_;
  example::Scenario world_;
  neo::Joints q_, velocity_;
  bool started_ = false, paused_ = false;
  double elapsed_ = 0;
  Clock::time_point received_{};
  rclcpp::Subscription<Command>::SharedPtr commands_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr start_;
  rclcpp::Publisher<Markers>::SharedPtr paths_;
  rclcpp::Publisher<Feedback>::SharedPtr states_;
  rclcpp::Publisher<Target>::SharedPtr targets_;
  rclcpp::Publisher<Scene>::SharedPtr scenes_;
  rclcpp::TimerBase::SharedPtr timer_;
};
} // namespace neo_ros

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<neo_ros::ScenarioNode>());
  } catch (const std::exception &error) {
    RCLCPP_ERROR(rclcpp::get_logger("neo_scenario"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
