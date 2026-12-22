// SPDX-License-Identifier: MIT
#include "check.hpp"
#include "detail.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <random>

using namespace neo;

int main() {
  using detail::segment_distance;
  const Vec3 a(0, 0, 0), b(1, 0, 0), c(.5, -1, 0), d(.5, 1, 0);
  CHECK(segment_distance(a, b, c, d) < 1e-12);
  CHECK(segment_distance(c, d, a, b) < 1e-12);
  CHECK(std::abs(segment_distance(a, b, a + d, b + d) - 1) < 1e-12);
  CHECK(std::abs(segment_distance(a, a, b, b) - 1) < 1e-12);
  CHECK(std::abs(segment_distance(a, b, d, d) - 1) < 1e-12);
  CHECK(std::abs(segment_distance(d, d, a, b) - 1) < 1e-12);
  CHECK(std::abs(segment_distance(a, b, 2 * b, 4 * b) - 1) < 1e-12);
  CHECK(std::abs(segment_distance(a, b, d + Vec3::UnitZ(), c + Vec3::UnitZ()) - 1) < 1e-12);

  Pose goal;
  const double pi = std::acos(-1);
  goal.orientation = Eigen::AngleAxisd(pi, Vec3::UnitY());
  CHECK(std::abs(pose_error(goal, {}).tail<3>().norm() - pi) < 1e-12);
  goal.orientation = Eigen::AngleAxisd(1.5 * pi, Vec3::UnitX());
  CHECK(std::abs(pose_error(goal, {})[3] + pi * .5) < 1e-12);
  goal.orientation.coeffs() *= -1;
  CHECK(std::abs(pose_error(goal, {})[3] + pi * .5) < 1e-12);
  CHECK(manipulability(Jacobian::Zero(6, 7)) == 0.0);
  CHECK(manipulability(Jacobian::Identity(6, 9)) == 1.0);

  rejects([] { make_model("unknown"); });
  rejects([] { Model({}); });
  auto joints = make_model("panda").joints();
  joints[0].speed = -1;
  rejects([&] { Model invalid(joints); });
  joints[0].speed = std::numeric_limits<double>::quiet_NaN();
  rejects([&] { Model invalid(joints); });

  std::mt19937 engine(42);
  double largest = 0;
  for (const char *name : {"ur5e", "panda", "iiwa14", "axis09"}) {
    const auto model = make_model(name);
    CHECK(model.within_limits(model.home()));
    CHECK(model.clearance(model.home()) > 0);
    rejects([&] { model.evaluate(Joints::Zero(model.dof() - 1)); });
    for (int sample = 0; sample < 32; ++sample) {
      auto q = model.home();
      for (int i = 0; i < model.dof(); ++i) {
        const auto &j = model.joints()[i];
        q[i] = std::uniform_real_distribution<double>(j.lower, j.upper)(engine);
      }
      const auto fk = model.evaluate(q);
      CHECK(std::abs(fk.tool.orientation.norm() - 1) < 1e-12);
      for (int i = 0; i < model.dof(); ++i) {
        constexpr double h = 1e-6;
        const Joints dq = Joints::Unit(q.size(), i) * h;
        const Twist fd =
            pose_error(model.evaluate(q + dq).tool, model.evaluate(q - dq).tool) / (2 * h);
        const double diff = (fd - fk.jacobian.col(i)).norm();
        CHECK(std::isfinite(diff));
        largest = std::max(largest, diff);
      }
    }
  }
  std::cout << "Worst central Jacobian error " << largest << '\n';
  CHECK(largest < 1e-8);
}
