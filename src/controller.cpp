// SPDX-License-Identifier: MIT
#include "detail.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace neo {

const char *to_string(Status status) noexcept {
  switch (status) {
  case Status::ok:
    return "ok";
  case Status::invalid_input:
    return "invalid input";
  case Status::joint_limit:
    return "joint limit";
  case Status::contact:
    return "insufficient initial clearance";
  case Status::infeasible:
    return "infeasible constraints";
  case Status::numerical_error:
    return "numerical error";
  case Status::iteration_limit:
    return "iteration budget exhausted";
  case Status::sampling_limit:
    return "sampling budget exhausted";
  case Status::predicted_contact:
    return "predicted contact";
  }
  return "unknown status";
}

Controller::Controller(Model model, Config config) : model_(std::move(model)), config_(config) {
  for (double value : {config.task_gain, config.twist_limit, config.joint_penalty,
                       config.slack_limit, config.distance_gain})
    if (!std::isfinite(value) || value <= 0)
      throw std::invalid_argument("Controller gains and limits must be positive and finite");
  if (!std::isfinite(config.manipulability_gain) || config.manipulability_gain < 0)
    throw std::invalid_argument("Expected a finite nonnegative manipulability gain");
}

namespace {
void add_joint_limits(detail::Problem &qp, const Model &model, const Joints &q, double dt) {
  constexpr double influence = .65, reserve = .035;
  for (int i = 0; i < model.dof(); ++i) {
    const auto &joint = model.joints()[i];
    for (double sign : {-1., 1.}) {
      const double room = sign > 0 ? joint.upper - q[i] : q[i] - joint.lower;
      const double damper = joint.speed * (room - reserve) / (influence - reserve);
      const double maximum = std::min({joint.speed, room / dt, damper});
      const auto kind = maximum < joint.speed ? ConstraintKind::joint_limit : ConstraintKind::speed;
      qp.add(sign * Joints::Unit(q.size(), i), maximum, {kind, i});
    }
  }
}

void add_distances(detail::Problem &qp, const Model &model, const Joints &q, const Scene &scene,
                   const detail::Gaps &gaps, const detail::Gaps &future, double dt, double gain,
                   Joints &gradient) {
  constexpr double h = 1e-5;
  const double scale = model.scale();
  const int first = qp.count;
  std::array<int, detail::max_gaps> indices{};
  for (int k = 0; k < gaps.count; ++k) {
    const auto tag = detail::gap_tag(model, static_cast<int>(scene.size()), k);
    const bool internal = tag.kind == ConstraintKind::self_collision;
    if (gaps.values[k] >= scale * (internal ? .07 : .15))
      continue;
    const double safe = scale * (internal ? .009 : .025);
    // Gap change with joints frozen. An approaching obstacle tightens the bound.
    const double relative = (future.values[k] - gaps.values[k]) / dt;
    indices[qp.count - first] = k;
    qp.add(Joints::Zero(q.size()), gain * (gaps.values[k] - safe) + relative, tag);
  }
  // Share each pair of FK evaluations across all active-distance derivatives.
  for (int i = 0; i < q.size(); ++i) {
    Joints delta = h * Joints::Unit(q.size(), i);
    const auto plus = model.evaluate(q + delta), minus = model.evaluate(q - delta);
    gradient[i] = (manipulability(plus.jacobian) - manipulability(minus.jacobian)) / (2 * h);
    if (first == qp.count)
      continue;
    const auto a = detail::gaps(model, plus, scene), b = detail::gaps(model, minus, scene);
    for (int row = first; row < qp.count; ++row) {
      const int k = indices[row - first];
      qp.rows[row].a[i] = (b.values[k] - a.values[k]) / (2 * h);
    }
  }
}

Status verify_motion(const Model &model, const Joints &q, const Joints &speed, const Scene &scene,
                     double dt, double &minimum) {
  const Joints delta = dt * speed;
  if (!model.within_limits(q + delta, 1e-8))
    return Status::joint_limit;
  double samples = std::max(2.0, delta.norm() / .012);
  for (const auto &sphere : scene)
    samples = std::max(samples, dt * sphere.velocity.norm() / (.006 * model.scale()));
  if (!std::isfinite(samples) || samples > 128.0)
    return Status::sampling_limit;
  const int steps = static_cast<int>(std::ceil(samples));
  for (int i = 1; i <= steps; ++i) {
    const double time = static_cast<double>(i) / steps;
    const auto pose = model.evaluate(q + time * delta);
    const double gap = detail::gaps(model, pose, scene, time * dt).minimum();
    if (!std::isfinite(gap))
      return Status::numerical_error;
    minimum = std::min(minimum, gap);
    if (minimum <= .004 * model.scale())
      return Status::predicted_contact;
  }
  return Status::ok;
}
} // namespace

Result Controller::step(const Joints &q, const Pose &target, double dt, const Scene &scene) const {
  Result result;
  result.velocity = Joints::Zero(model_.dof());
  auto &r = result.report;
  if (q.size() != model_.dof() || !q.allFinite() || !detail::valid_pose(target) ||
      !detail::valid_scene(scene) || !(dt >= 1e-5 && dt <= .1))
    return result;
  if (!model_.within_limits(q, 1e-8)) {
    result.status = Status::joint_limit;
    return result;
  }

  const auto fk = model_.evaluate(q);
  const Jacobian &j = fk.jacobian;
  const auto gaps = detail::gaps(model_, fk, scene);
  r.gap = r.swept_gap = gaps.minimum();
  if (!std::isfinite(r.gap) || r.gap <= .004 * model_.scale()) {
    result.status = Status::contact;
    return result;
  }
  const Twist error = pose_error(target, fk.tool);
  if (!std::isfinite(error.norm()))
    return result;
  r.desired =
      error * std::min(config_.task_gain, config_.twist_limit / std::max(1e-8, error.norm()));
  r.manipulability = manipulability(j);
  r.gradient.resize(q.size());
  detail::Problem qp;
  add_joint_limits(qp, model_, q, dt);
  for (int i = 0; i < 6; ++i) {
    const Joints row = j.row(i).transpose();
    qp.add(row, r.desired[i] + config_.slack_limit, {ConstraintKind::slack, i});
    qp.add(-row, config_.slack_limit - r.desired[i], {ConstraintKind::slack, i});
  }
  add_distances(qp, model_, q, scene, gaps, detail::gaps(model_, fk, scene, dt), dt,
                config_.distance_gain, r.gradient);

  // Substitute slack = desired - J * velocity, retaining both sides of its box.
  const double tracking = 1.0 / std::max(1e-5, error.lpNorm<1>());
  const double weight = .08 * config_.manipulability_gain / std::pow(model_.scale(), 3);
  qp.h = tracking * (j.transpose() * j);
  qp.h.diagonal().array() += config_.joint_penalty;
  qp.f = -tracking * (j.transpose() * r.desired) - weight * r.gradient;
  r.rows = qp.count;
  const auto answer = detail::solve(qp);
  r.iterations = answer.iterations;
  result.status = answer.status;
  if (answer.status != Status::ok)
    return result;

  r.kkt = answer.kkt;
  r.active_count = static_cast<int>(answer.multipliers.size());
  for (int i = 0; i < r.active_count; ++i)
    r.active[i] = qp.rows[answer.active[i]].tag;
  r.actual = j * answer.x;
  r.slack = r.desired - r.actual;
  r.manipulability_rate = r.gradient.dot(answer.x);
  result.status = verify_motion(model_, q, answer.x, scene, dt, r.swept_gap);
  if (result.status == Status::ok)
    result.velocity = answer.x;
  return result;
}

} // namespace neo
