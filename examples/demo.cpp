// SPDX-License-Identifier: MIT
#include "scenario.hpp"

#include <algorithm>
#include <charconv>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
struct Options {
  std::string robot = "panda";
  std::string csv;
  int steps = 1000;
  bool moving = true;
  bool compare = false;
  bool geometry = false;
};

Options parse(int argc, char **argv) {
  Options o;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--compare")
      o.compare = true;
    else if (arg == "--fixed")
      o.moving = false;
    else if (arg == "--geometry")
      o.geometry = true;
    else if (arg == "--robot" && i + 1 < argc)
      o.robot = argv[++i];
    else if (arg == "--csv" && i + 1 < argc)
      o.csv = argv[++i];
    else if (arg == "--steps" && i + 1 < argc) {
      const std::string value = argv[++i];
      const auto end = value.data() + value.size();
      const auto result = std::from_chars(value.data(), end, o.steps);
      if (result.ec != std::errc{} || result.ptr != end || o.steps < 1 || o.steps > 100000)
        throw std::invalid_argument("Expected --steps in [1, 100000]");
    } else
      throw std::invalid_argument("Unknown or incomplete option: " + arg);
  }
  if (o.geometry && o.csv.empty())
    throw std::invalid_argument("--geometry requires --csv PATH");
  return o;
}

// Export the same collision primitives that the optimizer uses. A renderer
// can replay the scene without maintaining its own copy of the robot model.
void geometry_header(std::ostream &out, const neo::Model &model, bool compare, std::size_t count) {
  const auto point = [&](const std::string &name) {
    for (char axis : {'x', 'y', 'z'})
      out << ',' << name << '_' << axis << "_m";
  };
  point("goal");
  for (std::size_t i = 0; i < count; ++i) {
    const auto name = "sphere" + std::to_string(i + 1);
    point(name);
    out << ',' << name << "_radius_m";
  }
  for (int i = 1; i <= model.dof(); ++i) {
    const auto name = "link" + std::to_string(i);
    point(name);
    out << ',' << name << "_radius_m";
    if (compare)
      point("unaware_" + name);
  }
}

void geometry_row(std::ostream &out, const neo::Model &model, const neo::Vec3 &goal,
                  const neo::Scene &scene, const neo::Joints &q, const neo::Joints *reference) {
  const auto point = [&](const neo::Vec3 &p) {
    out << ',' << p.x() << ',' << p.y() << ',' << p.z();
  };
  point(goal);
  for (const auto &sphere : scene) {
    point(sphere.center);
    out << ',' << sphere.radius;
  }
  const auto fk = model.evaluate(q);
  const auto other = reference ? model.evaluate(*reference) : fk;
  for (int i = 0; i < model.dof(); ++i) {
    point(fk.origins[i + 1]);
    out << ',' << model.joints()[i].radius;
    if (reference)
      point(other.origins[i + 1]);
  }
}

void run(const Options &options) {
  const neo::Controller controller(neo::make_model(options.robot));
  const auto &model = controller.model();
  const example::Scenario world(model, options.moving);
  auto q = world.start;
  auto reference = q;
  const double dt = example::period;
  std::ofstream out;
  if (!options.csv.empty()) {
    out.exceptions(std::ios::failbit | std::ios::badbit);
    out.open(options.csv);
    out << "time_s,x_m,y_m,z_m,obstacle_y_m,position_error_m,orientation_error_rad,"
           "clearance_m,swept_gap_m,sphere_gap_m,manipulability_m3,active_obstacle,kkt";
    for (int i = 0; i < model.dof(); ++i)
      out << ",q" << i + 1 << "_rad";
    for (int i = 0; i < model.dof(); ++i)
      out << ",dq" << i + 1 << "_rad_s";
    if (options.compare)
      out << ",unaware_sphere_gap_m";
    if (options.geometry)
      geometry_header(out, model, options.compare, world.at(0).size());
    out << '\n' << std::setprecision(15);
  }

  double gap = 1e9, sphere_gap = 1e9, worst = 0, unaware_gap = 1e9;
  double position_sum = 0, angle_sum = 0;
  int active_steps = 0;
  std::vector<double> timings;
  timings.reserve(options.steps);
  for (int i = 0; i < options.steps; ++i) {
    const double t = i * dt;
    const auto scene = world.at(t);
    const auto goal = world.goal_at(model, t);
    const auto before = std::chrono::steady_clock::now();
    const auto step = controller.step(q, goal, dt, scene);
    const auto after = std::chrono::steady_clock::now();
    timings.push_back(std::chrono::duration<double, std::micro>(after - before).count());
    if (!step)
      throw std::runtime_error(std::string("Step ") + std::to_string(i) +
                               " rejected: " + neo::to_string(step.status));
    const auto &r = step.report;
    const bool avoiding = example::touches_obstacle_constraint(r);
    active_steps += avoiding ? 1 : 0;
    gap = std::min(gap, r.swept_gap);
    const double current_sphere_gap = model.sphere_clearance(q, scene);
    sphere_gap = std::min(sphere_gap, current_sphere_gap);
    worst = std::max(worst, r.kkt);
    const auto tool = model.evaluate(q).tool;
    const auto error = neo::pose_error(goal, tool);
    position_sum += error.head<3>().norm();
    angle_sum += error.tail<3>().norm();
    if (out.is_open()) {
      out << t << ',' << tool.position.x() << ',' << tool.position.y() << ',' << tool.position.z()
          << ',' << scene[0].center.y() << ',' << error.head<3>().norm() << ','
          << error.tail<3>().norm() << ',' << r.gap << ',' << r.swept_gap << ','
          << current_sphere_gap << ',' << r.manipulability << ',' << static_cast<int>(avoiding)
          << ',' << r.kkt;
      for (double angle : q)
        out << ',' << angle;
      for (double speed : step.velocity)
        out << ',' << speed;
    }
    if (options.compare) {
      const double distance = model.sphere_clearance(reference, scene);
      unaware_gap = std::min(unaware_gap, distance);
      if (out.is_open())
        out << ',' << distance;
    }
    if (options.geometry)
      geometry_row(out, model, goal.position, scene, q, options.compare ? &reference : nullptr);
    if (options.compare) {
      // Only the offline comparison solver is blind to the external spheres.
      const auto reference_step = controller.step(reference, goal, dt);
      if (!reference_step)
        throw std::runtime_error("Reference rollout failed");
      reference += dt * reference_step.velocity;
    }
    if (out.is_open())
      out << '\n';
    q += dt * step.velocity;
  }
  if (out.is_open())
    out.close();
  const auto final_error =
      neo::pose_error(world.goal_at(model, options.steps * dt), model.evaluate(q).tool);
  std::sort(timings.begin(), timings.end());
  std::cout << options.robot << " | " << options.steps << " steps at " << dt << " s\n"
            << "Mean error (mm, rad): " << 1000 * position_sum / options.steps << ", "
            << angle_sum / options.steps << "\n"
            << "Final error (mm, rad): " << final_error.head<3>().norm() * 1000 << ", "
            << final_error.tail<3>().norm() << "\nMinimum sampled clearance (mm): " << gap * 1000
            << "\nMinimum sphere gap at ticks (mm): " << sphere_gap * 1000
            << "\nSteps with an active obstacle constraint: " << active_steps
            << "\nMaximum KKT residual: " << worst
            << "\nSolve + geometry, p50 / p95 (us): " << timings[timings.size() / 2] << " / "
            << timings[(timings.size() - 1) * 95 / 100] << '\n';
  if (options.compare)
    std::cout << "Reference sphere gap without sphere input (mm): " << 1000 * unaware_gap << '\n';
}
} // namespace

int main(int argc, char **argv) {
  if (argc == 2 && std::string(argv[1]) == "--help") {
    std::cout << "neo_demo [--robot panda|ur5e|iiwa14|axis09] [--steps N] [--fixed] "
                 "[--csv trace.csv] [--compare] [--geometry]\n";
    return 0;
  }
  try {
    run(parse(argc, argv));
    return 0;
  } catch (const std::exception &error) {
    std::cerr << "neo_demo: " << error.what() << '\n';
    return 1;
  }
}
