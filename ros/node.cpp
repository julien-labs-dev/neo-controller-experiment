// SPDX-License-Identifier: MIT
#include "inputs.hpp"
#include "markers.hpp"

#include <diagnostic_msgs/msg/diagnostic_array.hpp>

#include <iomanip>
#include <memory>
#include <sstream>
#include <string>

namespace neo_ros {
using Diagnostics = diagnostic_msgs::msg::DiagnosticArray;
using Health = diagnostic_msgs::msg::DiagnosticStatus;

class VelocityNode final : public rclcpp::Node {
public:
  VelocityNode()
      : Node("neo_controller"), options_(*this), inputs_(options_),
        controller_(neo::make_model(options_.model), tuning()) {
    commands_ = create_publisher<Command>("velocity_controller/commands", 1);
    health_ = create_publisher<Diagnostics>("diagnostics", 5);
    visual_ = create_publisher<Markers>("markers", 1);
    output_.data.resize(options_.names.size(), 0.0);
    scene_.reserve(neo::max_spheres);
    // One callback group, one executor. A control tick sees complete snapshots.
    joints_ = create_subscription<Feedback>(
        "joint_states", rclcpp::SensorDataQoS().keep_last(1),
        [this](Feedback::ConstSharedPtr msg) { inputs_.read(*msg, now().nanoseconds()); });
    goals_ = create_subscription<Target>("target_pose", 1, [this](Target::ConstSharedPtr msg) {
      inputs_.read(*msg, now().nanoseconds());
    });
    scenes_ = create_subscription<Scene>("obstacles", 1, [this](Scene::ConstSharedPtr msg) {
      inputs_.read(*msg, now().nanoseconds());
    });
    timer_ = create_wall_timer(options_.period, [this] { tick(); });
  }

private:
  neo::Config tuning() {
    neo::Config config;
    config.manipulability_gain = parameter<double>(*this, "manipulability_gain", 1.0);
    return config;
  }

  void tick() {
    const auto wall = Clock::now();
    const auto stamp = now();
    if (stamp.nanoseconds() < previous_stamp_)
      inputs_.reset();
    previous_stamp_ = stamp.nanoseconds();
    auto fault = inputs_.fault(previous_stamp_, wall);
    if (wall - last_tick_ > 3 * options_.period)
      fault = "late tick";
    last_tick_ = wall;

    neo::Result result;
    if (!fault) {
      inputs_.predict(previous_stamp_, scene_);
      const double dt = std::chrono::duration<double>(options_.period).count();
      result = controller_.step(inputs_.positions(), inputs_.target(), dt, scene_);
      if (!result)
        fault = neo::to_string(result.status);
      if (Clock::now() - wall > options_.period)
        fault = "control deadline exceeded";
    }

    // Never hold the last successful command across a fault.
    if (fault)
      std::fill(output_.data.begin(), output_.data.end(), 0.0);
    else
      std::copy(result.velocity.begin(), result.velocity.end(), output_.data.begin());
    commands_->publish(output_);

    const char *reason = fault ? fault : "tracking";
    if (wall - last_report_ >= Milliseconds(100) || last_message_ != reason) {
      report(stamp, reason, fault ? nullptr : &result.report);
      last_message_ = reason;
      last_report_ = wall;
    }
  }

  void report(const rclcpp::Time &stamp, const char *reason, const neo::Report *data) {
    Diagnostics message;
    message.header.stamp = stamp;
    message.header.frame_id = options_.frame;
    auto &status = message.status.emplace_back();
    status.name = get_fully_qualified_name();
    status.hardware_id = options_.model;
    status.level = data ? Health::OK : Health::ERROR;
    status.message = reason;
    if (data) {
      const auto &model = controller_.model();
      const auto error =
          neo::pose_error(inputs_.target(), model.evaluate(inputs_.positions()).tool);
      const auto metric = [&](const char *key, double value) {
        auto &pair = status.values.emplace_back();
        pair.key = key;
        std::ostringstream stream;
        stream << std::setprecision(10) << value;
        pair.value = stream.str();
      };
      metric("position_error_m", error.head<3>().norm());
      metric("orientation_error_rad", error.tail<3>().norm());
      metric("gap_m", data->gap);
      metric("manipulability_m3", data->manipulability);
      metric("active_constraints", data->active_count);
      metric("active_obstacle_rows",
             std::count_if(data->active.begin(), data->active.begin() + data->active_count,
                           [](const neo::Constraint &row) {
                             return row.kind == neo::ConstraintKind::obstacle;
                           }));
      metric("kkt_residual", data->kkt);
      if (visual_->get_subscription_count() > 0)
        visual_->publish(
            make_markers(message.header, model, inputs_.positions(), scene_, inputs_.target()));
    }
    health_->publish(message);
  }

  Options options_;
  Inputs inputs_;
  neo::Controller controller_;
  neo::Scene scene_;
  Command output_;
  Clock::time_point last_tick_ = Clock::now(), last_report_{};
  int64_t previous_stamp_ = 0;
  std::string last_message_;
  rclcpp::Publisher<Command>::SharedPtr commands_;
  rclcpp::Publisher<Diagnostics>::SharedPtr health_;
  rclcpp::Publisher<Markers>::SharedPtr visual_;
  rclcpp::Subscription<Feedback>::SharedPtr joints_;
  rclcpp::Subscription<Target>::SharedPtr goals_;
  rclcpp::Subscription<Scene>::SharedPtr scenes_;
  rclcpp::TimerBase::SharedPtr timer_;
};
} // namespace neo_ros

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<neo_ros::VelocityNode>());
  } catch (const std::exception &error) {
    RCLCPP_ERROR(rclcpp::get_logger("neo_controller"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
