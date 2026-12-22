// SPDX-License-Identifier: MIT
#include "neo/model.hpp"

#include <cmath>
#include <stdexcept>
#include <utility>

namespace neo {
namespace {
constexpr double degree = 3.14159265358979323846 / 180.0;

// The simulator defines capsule thickness as a fraction of the arm scale.
Model with_radii(std::vector<Joint> joints) {
  double length = 0;
  for (const auto &j : joints)
    length += std::hypot(j.a, j.d);
  constexpr double ur[] = {.110, .079, .065, .060, .053, .045};
  for (std::size_t i = 0; i < joints.size(); ++i) {
    const double fraction = joints.size() == 6 ? ur[i] : .048 - .003 * static_cast<double>(i);
    joints[i].radius = .81 * length * fraction;
  }
  return Model(std::move(joints));
}

Joint symmetric(double a, double d, double twist, double limit, double speed, double home) {
  return {a, d, twist * degree, -limit * degree, limit * degree, speed * degree, home * degree, 0};
}
} // namespace

Model make_model(std::string_view name) {
  if (name == "panda")
    return with_radii({{0, .333, -90 * degree, -2.8973, 2.8973, 2.175, 0, 0},
                       {0, 0, 90 * degree, -1.7628, 1.7628, 2.175, -35 * degree, 0},
                       {.0825, .316, 90 * degree, -2.8973, 2.8973, 2.175, 0, 0},
                       {-.0825, 0, -90 * degree, -3.0718, -.0698, 2.175, -125 * degree, 0},
                       {0, .384, 90 * degree, -2.8973, 2.8973, 2.61, 0, 0},
                       {.088, 0, 90 * degree, -.0175, 3.7525, 2.61, 100 * degree, 0},
                       {0, .107, 0, -2.8973, 2.8973, 2.61, 45 * degree, 0}});
  if (name == "ur5e")
    return with_radii(
        {symmetric(0, .1625, 90, 360, 180, 180), symmetric(-.425, 0, 0, 360, 180, -112),
         symmetric(-.3922, 0, 0, 160, 180, 96), symmetric(0, .1333, 90, 360, 180, -74),
         symmetric(0, .0997, -90, 360, 180, -90), symmetric(0, .0996, 0, 360, 180, 0)});
  if (name == "iiwa14")
    return with_radii({symmetric(0, .36, -90, 170, 85, 0), symmetric(0, 0, 90, 120, 85, -20),
                       symmetric(0, .42, -90, 170, 100, 0), symmetric(0, 0, 90, 120, 75, 92),
                       symmetric(0, .4, -90, 170, 130, 0), symmetric(0, 0, 90, 120, 135, 40),
                       symmetric(0, .126, 0, 175, 135, 0)});
  if (name == "axis09")
    return with_radii({symmetric(0, .18, -90, 180, 90, 0), symmetric(0, 0, 90, 145, 90, -16),
                       symmetric(0, .32, 90, 180, 110, 0), symmetric(0, 0, -90, 155, 110, -124),
                       symmetric(0, .21, -90, 180, 120, 0), symmetric(0, 0, 90, 135, 120, 20),
                       symmetric(0, .145, 90, 180, 145, 0), symmetric(0, 0, -90, 150, 145, -52),
                       symmetric(0, .129, 0, 180, 180, 0)});
  throw std::invalid_argument("Unknown model. Choose panda, ur5e, iiwa14 or axis09");
}
} // namespace neo
