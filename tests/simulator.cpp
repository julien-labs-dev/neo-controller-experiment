// SPDX-License-Identifier: MIT
#include "check.hpp"
#include "scenario.hpp"

#include <algorithm>
#include <fstream>
#include <iostream>
#include <sstream>

// Replay independent inputs, so roundoff in one integration never masks a later error.
int main(int argc, char **argv) {
  CHECK(argc == 2);
  std::ifstream input(argv[1]);
  std::string line;
  CHECK(std::getline(input, line));
  int cases = 0, active = 0;
  double max_velocity = 0, max_gradient = 0, max_slack = 0, max_gap = 0;
  while (std::getline(input, line)) {
    std::replace(line.begin(), line.end(), ',', ' ');
    std::istringstream row(line);
    std::string robot;
    int tick;
    CHECK(row >> robot >> tick);
    const neo::Controller controller(neo::make_model(robot));
    const example::Scenario demo(controller.model());
    const int n = controller.model().dof();
    const auto vector = [&] {
      neo::Joints values(neo::max_dof);
      for (double &value : values)
        CHECK(row >> value);
      values.conservativeResize(n);
      return values;
    };
    const auto q = vector(), velocity = vector(), gradient = vector();
    neo::Twist slack;
    for (double &value : slack)
      CHECK(row >> value);
    double merit, gap;
    int count;
    CHECK(row >> merit >> gap >> count);
    CHECK((row >> std::ws).eof());
    const auto result =
        controller.step(q, demo.target, example::period, demo.at(example::period * tick));
    CHECK(result);
    const auto &r = result.report;
    CHECK(r.kkt < 1e-5);
    CHECK(r.active_count == count);
    CHECK(std::abs(r.manipulability - merit) < 1e-11);
    max_velocity = std::max(max_velocity, (result.velocity - velocity).norm());
    max_gradient = std::max(max_gradient, (r.gradient - gradient).norm());
    max_slack = std::max(max_slack, (r.slack - slack).norm());
    max_gap = std::max(max_gap, std::abs(r.gap - gap));
    ++cases;
    if (count > 0)
      ++active;
  }
  std::cout << cases << " JS fixtures (" << active << " constrained). Max differences "
            << "dq=" << max_velocity << " gradient=" << max_gradient << " slack=" << max_slack
            << " gap=" << max_gap << std::endl;
  CHECK(cases == 32 && active >= 12);
  CHECK(max_velocity < 1e-6);
  CHECK(max_gradient < 1e-7);
  CHECK(max_slack < 1e-7);
  CHECK(max_gap < 1e-10);
}
