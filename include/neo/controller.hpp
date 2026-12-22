// SPDX-License-Identifier: MIT
#pragma once

#include "neo/model.hpp"

namespace neo {

/// Default tuning mirrors the interactive 6D planner.
struct Config {
  double task_gain = 2.5;           ///< Proportional pose gain, inverse seconds.
  double twist_limit = 1.8;         ///< Norm cap on the mixed linear and angular reference.
  double joint_penalty = 0.01;      ///< Positive diagonal regularization of the velocity cost.
  double slack_limit = 10.0;        ///< Absolute bound per twist slack component, m/s or rad/s.
  double manipulability_gain = 1.0; ///< Zero disables this objective, not collision checks.
  double distance_gain = 4.0;       ///< Rate of approach to the clearance reserve, inverse seconds.
};

enum class Status {
  ok,
  invalid_input,
  joint_limit,
  contact,
  infeasible,
  numerical_error,
  iteration_limit,
  sampling_limit,
  predicted_contact
};
const char *to_string(Status status) noexcept;

enum class ConstraintKind { speed, joint_limit, slack, obstacle, floor, self_collision };

/// Joint, link and obstacle indices are zero-based. -1 indicates an unused field.
struct Constraint {
  ConstraintKind kind = ConstraintKind::speed;
  int index = -1;
  int other = -1;
};

/// Diagnostics for one solved QP. Twists use linear then angular base-frame components.
struct Report {
  Twist desired = Twist::Zero(); ///< Capped task velocity, m/s and rad/s.
  Twist actual = Twist::Zero();  ///< Predicted J times joint velocity, not measured motion.
  Twist slack = Twist::Zero();   ///< Desired minus achieved twist.
  Joints gradient;               ///< Manipulability derivatives with respect to the joint angles.
  double manipulability = 0.0;   ///< Yoshikawa measure at the start of the step.
  double manipulability_rate = 0.0; ///< Linearized time derivative along the command.
  double gap = 0.0;                 ///< Current minimum clearance, m.
  double swept_gap = 0.0;           ///< Smallest clearance sampled through the next step, m.
  double kkt = 0.0;                 ///< Maximum unscaled optimality residual.
  int iterations = 0;               ///< Active-set pivots including partial steps.
  int rows = 0;                     ///< Number of inequalities in this QP.
  int active_count = 0;             ///< Valid entries in active, in solver order.
  std::array<Constraint, max_dof> active{};
};

struct Result {
  Status status = Status::invalid_input;
  Joints velocity; ///< rad/s. Always zero on a rejected step.
  Report report;   ///< Only fully populated on success.
  explicit operator bool() const noexcept { return status == Status::ok; }
};

/// Stateless resolved-rate controller. All inputs are in the same fixed base frame.
class Controller {
public:
  explicit Controller(Model model, Config config = {});
  const Model &model() const noexcept { return model_; }
  const Config &config() const noexcept { return config_; }
  /// Compute the velocity command for a single integration horizon.
  /// @param q Joint angles in model order, radians.
  /// @param target Desired flange pose in the base frame, with a unit quaternion.
  /// @param dt Integration horizon in seconds, between 0.00001 and 0.1 inclusive.
  /// @param scene Up to eight sphere observations at the instant of the joint sample.
  /// @return Check status before using the report. Rejections return zero velocity.
  [[nodiscard]] Result step(const Joints &q, const Pose &target, double dt,
                            const Scene &scene = {}) const;

private:
  Model model_;
  Config config_;
};

} // namespace neo
