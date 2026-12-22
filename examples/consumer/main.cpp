// SPDX-License-Identifier: MIT
#include <neo/controller.hpp>

#include <iostream>

int main() {
  const neo::Controller controller(neo::make_model("panda"));
  const auto q = controller.model().home();
  auto goal = controller.model().evaluate(q).tool;
  goal.position.y() += 0.05;
  const auto step = controller.step(q, goal, 0.01);
  if (!step) {
    std::cerr << neo::to_string(step.status) << '\n';
    return 1;
  }
  std::cout << "Joint velocity (rad/s): " << step.velocity.transpose() << '\n';
  return step.report.actual.y() > 0.0 ? 0 : 1;
}
