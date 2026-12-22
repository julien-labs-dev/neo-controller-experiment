// SPDX-License-Identifier: MIT
#include "check.hpp"
#include "scenario.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <limits>

using namespace neo;
using example::period;

namespace {
void check_stopped(const Result &r, Status expected, int n = 7) {
  CHECK(!r);
  if (r.status != expected)
    throw std::runtime_error(std::string("Expected ") + to_string(expected) + ", got " +
                             to_string(r.status));
  CHECK(r.velocity.size() == n && r.velocity.isZero(0));
}

void bad_inputs() {
  const auto model = make_model("panda");
  const Controller c(model);
  const auto q = model.home();
  auto goal = model.evaluate(q).tool;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  for (double invalid : {-1., 0., 1., nan})
    check_stopped(c.step(q, goal, invalid), Status::invalid_input);
  check_stopped(c.step(Joints::Zero(6), goal, period), Status::invalid_input);
  check_stopped(c.step(Joints::Constant(7, nan), goal, period), Status::invalid_input);
  auto limit = q;
  limit[0] = model.joints().front().upper + .1;
  check_stopped(c.step(limit, goal, period), Status::joint_limit);
  check_stopped(c.step(q, goal, period, {{goal.position, .01}}), Status::contact);
  check_stopped(c.step(q, goal, period, {{goal.position, -.3}}), Status::invalid_input);
  check_stopped(c.step(q, goal, period, {{goal.position, .01, {nan, 0, 0}}}),
                Status::invalid_input);
  check_stopped(c.step(q, goal, period, Scene(9, {{5, 0, 0}, .2})), Status::invalid_input);
  check_stopped(c.step(q, goal, period, {{{5, 0, 0}, .2, {800, 0, 0}}}), Status::sampling_limit);
  // Both endpoints are clear. A sphere crosses the fixed first link between samples.
  const Scene fast = {{{0, -.32, .16}, .015, {0, 64, 0}}};
  Scene beyond = fast;
  beyond[0].center += period * beyond[0].velocity;
  CHECK(model.clearance(q, fast) > 0);
  CHECK(model.clearance(q, beyond) > 0);
  check_stopped(c.step(q, goal, period, fast), Status::predicted_contact);
  Joints folded(7);
  folded << -1.39994, -1.60190, -2.78938, -3.05890, -1.51511, 3.71133, -.33471;
  CHECK(model.within_limits(folded));
  CHECK(model.clearance(folded) < -.02);
  check_stopped(c.step(folded, goal, period), Status::contact);
  goal.position.x() = nan;
  check_stopped(c.step(q, goal, period), Status::invalid_input);
  goal.position.setZero();
  goal.orientation.coeffs().setZero();
  check_stopped(c.step(q, goal, period), Status::invalid_input);
  Config cfg;
  cfg.joint_penalty = 0;
  rejects([&] { Controller invalid(model, cfg); });
  cfg = Config{};
  cfg.manipulability_gain = nan;
  rejects([&] { Controller invalid(model, cfg); });
}

void limits_and_merit() {
  const auto model = make_model("panda");
  const Controller c(model);
  // The symmetric home posture has almost no manipulability slope in the null space.
  auto q = example::Scenario(model).start;
  const auto target = model.evaluate(q).tool;
  Config no_gain;
  no_gain.manipulability_gain = 0;
  const auto still = Controller(model, no_gain).step(q, target, period);
  CHECK(still && still.velocity.norm() < 1e-8);
  const auto step = c.step(q, target, period);
  CHECK(step && step.report.manipulability_rate > 1e-7);
  CHECK(step.report.actual.norm() < 1e-5);
  CHECK(manipulability(model.evaluate(q + period * step.velocity).jacobian) >
        step.report.manipulability);

  for (double sign : {-1., 1.}) {
    q[0] = sign * (model.joints()[0].upper - .001);
    const auto near = c.step(q, model.evaluate(q).tool, period);
    CHECK(near && sign * near.velocity[0] < 0);
    CHECK(near.report.active_count >= 1);
  }
  // An approaching object at the fixed pedestal cannot be avoided by any qdot.
  Scene threat = {{{0, -.12, .15}, .02, {0, .3, 0}}};
  check_stopped(c.step(model.home(), target, period, threat), Status::infeasible);
  // The exact same geometry becomes feasible when the obstacle recedes.
  threat[0].velocity.y() = -.3;
  CHECK(c.step(model.home(), target, period, threat));

  // A near-zero slack budget forces a large, unreachable twist to be rejected.
  Config tight;
  tight.slack_limit = 1e-8;
  auto slow = model.joints();
  for (auto &joint : slow)
    joint.speed = 1e-4;
  const Controller limited(Model(slow), tight);
  auto distant = model.evaluate(model.home()).tool;
  distant.position.y() += 1.0;
  check_stopped(limited.step(model.home(), distant, period), Status::infeasible);
}

void check_recovery_direction() {
  const Controller c(make_model("panda"));
  const auto &m = c.model();
  const auto target = m.evaluate(m.home()).tool;
  const auto check = [&](const Joints &q, Constraint binding, double reserve) {
    const double gap = m.clearance(q);
    CHECK(gap > .004 * m.scale() && gap < reserve * m.scale());
    const auto step = c.step(q, target, period);
    CHECK(step);
    const auto &r = step.report;
    CHECK(std::any_of(r.active.begin(), r.active.begin() + r.active_count,
                      [&](const Constraint &row) {
                        return row.kind == binding.kind && row.index == binding.index &&
                               row.other == binding.other;
                      }));
    CHECK(m.clearance(q + period * step.velocity) > gap + 1e-6);
  };
  // Poses just inside each damper reserve but outside the contact cutoff.
  // The optimizer must increase separation even while tracking the home pose.
  Joints q(7);
  q << .3092535488, -.1999734218, 2.139995119, -.8339875625, 2.693056608, 3.575540647, -2.544237924;
  check(q, {ConstraintKind::self_collision, 4, 6}, .009);
  q << -1.214563415, -1.386062334, -2.556221997, -1.286682609, 1.291239519, .9615785999,
      .5748039692;
  check(q, {ConstraintKind::floor, 5}, .025);
}

void capacity() {
  const Controller c(make_model("axis09"));
  const auto q = c.model().home();
  const auto goal = c.model().evaluate(q).tool;
  Scene full(max_spheres, {{3, 1, 1}, .02});
  const auto step = c.step(q, goal, period, full);
  CHECK(step && step.velocity.size() == max_dof);
  // Check that the final sphere is processed even when all slots are occupied.
  full.back().center = goal.position;
  check_stopped(c.step(q, goal, period, full), Status::contact, max_dof);
  full.push_back(full.front());
  check_stopped(c.step(q, goal, period, full), Status::invalid_input, max_dof);
}

void moving_rollout(const char *id) {
  const Controller c(make_model(id));
  const auto &model = c.model();
  const example::Scenario demo(model, true);
  auto q = demo.start, baseline = q;
  std::array<int, 4> hits{};
  double blind_gap = 1, low_y = std::numeric_limits<double>::infinity(), high_y = -low_y;
  for (int tick = 0; tick < 2000; ++tick) {
    const double t = tick * period;
    const auto scene = demo.at(t), next = demo.at(t + period);
    CHECK(scene.size() == hits.size());
    for (std::size_t i = 0; i < scene.size(); ++i) {
      CHECK((scene[i].center + period * scene[i].velocity - next[i].center).norm() < 1e-10);
      for (std::size_t j = 0; j < i; ++j)
        CHECK((scene[i].center - scene[j].center).norm() > scene[i].radius + scene[j].radius);
    }
    const auto goal = demo.goal_at(model, t);
    const auto step = c.step(q, goal, period, scene);
    const auto blind = c.step(baseline, goal, period);
    CHECK(step && blind);
    CHECK(step.report.swept_gap > .004 * model.scale());
    for (int i = 0; i < step.report.active_count; ++i) {
      const auto &row = step.report.active[i];
      if (row.kind == ConstraintKind::obstacle)
        ++hits.at(row.other);
    }
    blind_gap = std::min(blind_gap, model.sphere_clearance(baseline, scene));
    // A frozen arm can be far from the goal. Measure the actual sweep on the second lap.
    if (t >= example::Scenario::cycle) {
      const double y = model.evaluate(q).tool.position.y();
      low_y = std::min(low_y, y);
      high_y = std::max(high_y, y);
    }
    q += period * step.velocity;
    baseline += period * blind.velocity;
  }
  CHECK(blind_gap < 0);
  CHECK(high_y - low_y > .30);
  CHECK(std::count_if(hits.begin(), hits.end(), [](int n) { return n > 10; }) >= 3);
}

void rollout(const char *id) {
  const Controller c(make_model(id));
  const auto &model = c.model();
  const example::Scenario demo(model);
  auto q = demo.start;
  int avoidance = 0;
  double minimum = 1e6;
  for (int tick = 0; tick < 500; ++tick) {
    const auto scene = demo.at(tick * period);
#ifdef EIGEN_RUNTIME_NO_MALLOC
    Eigen::internal::set_is_malloc_allowed(false);
#endif
    const auto result = c.step(q, demo.target, period, scene);
#ifdef EIGEN_RUNTIME_NO_MALLOC
    Eigen::internal::set_is_malloc_allowed(true);
#endif
    CHECK(result);
    const auto &r = result.report;
    CHECK(r.kkt < 1e-5 && r.iterations <= 100);
    CHECK((r.desired - r.actual - r.slack).norm() < 1e-13);
    CHECK(r.slack.lpNorm<Eigen::Infinity>() <= c.config().slack_limit + 1e-8);
    CHECK((model.evaluate(q).jacobian * result.velocity - r.actual).norm() < 1e-12);
    CHECK(r.swept_gap > .004 * model.scale());
    minimum = std::min(minimum, r.swept_gap);
    if (example::touches_obstacle_constraint(r))
      ++avoidance;
    for (int i = 0; i < model.dof(); ++i)
      CHECK(std::abs(result.velocity[i]) <= model.joints()[i].speed + 1e-8);
    q += result.velocity * period;
    CHECK(model.within_limits(q));
    CHECK(model.clearance(q, demo.at((tick + 1) * period)) > 0);
  }
  const auto error = pose_error(demo.target, model.evaluate(q).tool);
  CHECK(error.head<3>().norm() < .0001);
  CHECK(error.tail<3>().norm() < .0001);
  CHECK(avoidance >= 10);
  std::cout << id << " minimum gap (m) " << minimum << " active steps " << avoidance << '\n';
}
} // namespace

int main() {
  bad_inputs();
  limits_and_merit();
  check_recovery_direction();
  capacity();
  for (const char *id : {"panda", "ur5e", "iiwa14", "axis09"}) {
    rollout(id);
    moving_rollout(id);
  }
}
