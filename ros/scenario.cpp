// SPDX-License-Identifier: MIT
#include "scenario.hpp"
#include "common.hpp"

#include <memory>

namespace neo_ros {
class ScenarioNode final : public rclcpp::Node {
public:
  ScenarioNode()
      : Node("neo_scenario"), options_(*this), model_(neo::make_model(options_.model)),
        world_(model_), q_(world_.start), velocity_(neo::Joints::Zero(model_.dof())) {
    targets_ = create_publisher<Target>("target_pose", 1);
    scenes_ = create_publisher<Scene>("obstacles", 1);
    if (parameter(*this, "simulate_feedback", true))
      states_ = create_publisher<Feedback>("joint_states", 1);
    commands_ = create_subscription<Command>("velocity_controller/commands", 1,
                                             [this](Command::ConstSharedPtr msg) { read(*msg); });
    timer_ = create_wall_timer(options_.period, [this] { tick(); });
  }

private:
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

    Target goal;
    goal.header = header;
    goal.pose.position = point(world_.target.position);
    goal.pose.orientation = quaternion(world_.target.orientation);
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
  bool started_ = false;
  double elapsed_ = 0;
  Clock::time_point received_{};
  rclcpp::Subscription<Command>::SharedPtr commands_;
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
