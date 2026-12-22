// SPDX-License-Identifier: MIT
#include "detail.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>

namespace neo::detail {
namespace {
double clamp01(double x) {
  return std::clamp(x, 0.0, 1.0);
}

Vec3 trim_end(const Vec3 &from, const Vec3 &towards, double trim) {
  const Vec3 segment = towards - from;
  const double length = segment.norm();
  if (length <= trim)
    return towards;
  return from + segment * (trim / length);
}
} // namespace

// Closest points on two finite segments. Also covers coincident DH origins.
double segment_distance(const Vec3 &a, const Vec3 &b, const Vec3 &c, const Vec3 &d) {
  const Vec3 u = b - a, v = d - c, w = a - c;
  const double uu = u.squaredNorm(), uv = u.dot(v), vv = v.squaredNorm();
  const double uw = u.dot(w), vw = v.dot(w);
  const double det = uu * vv - uv * uv;
  double s = det > 1e-14 * uu * vv ? clamp01((uv * vw - vv * uw) / det) : 0;
  double t = vv > 1e-18 ? (uv * s + vw) / vv : 0;
  if (t < 0 || t > 1 || vv <= 1e-18) {
    t = clamp01(t);
    s = uu > 1e-18 ? clamp01((uv * t - uw) / uu) : 0;
  }
  return (w + s * u - t * v).norm();
}

bool valid_scene(const Scene &scene) {
  return scene.size() <= max_spheres &&
         std::all_of(scene.begin(), scene.end(), [](const Sphere &s) {
           return s.center.allFinite() && s.velocity.allFinite() && std::isfinite(s.radius) &&
                  s.radius > 0 && std::isfinite(s.center.squaredNorm()) &&
                  std::isfinite(s.velocity.squaredNorm());
         });
}

double Gaps::minimum() const {
  return *std::min_element(values.begin(), values.begin() + count);
}

Gaps gaps(const Model &model, const Kinematics &fk, const Scene &scene, double seconds) {
  Gaps out;
  const auto &p = fk.origins;
  const auto &link = model.joints();
  for (const auto &sphere : scene) {
    const Vec3 center = sphere.center + seconds * sphere.velocity;
    for (int i = 0; i < model.dof(); ++i)
      out.values[out.count++] =
          segment_distance(p[i], p[i + 1], center, center) - link[i].radius - sphere.radius;
  }
  // The first link is fixed to the support plane. Protect both ends of all other capsules.
  for (int i = 1; i < model.dof(); ++i)
    out.values[out.count++] = std::min(p[i].z(), p[i + 1].z()) - link[i].radius;
  for (const auto &pair : model.pairs()) {
    const auto i = pair.first, j = pair.second;
    const Vec3 b = trim_end(p[i + 1], p[i], pair.trim);
    const Vec3 c = trim_end(p[j], p[j + 1], pair.trim);
    out.values[out.count++] =
        segment_distance(p[i], b, c, p[j + 1]) - link[i].radius - link[j].radius;
  }
  return out;
}

Constraint gap_tag(const Model &model, int spheres, int gap) {
  const int n = model.dof();
  if (gap < spheres * n)
    return {ConstraintKind::obstacle, gap % n, gap / n};
  gap -= spheres * n;
  if (gap < n - 1)
    return {ConstraintKind::floor, gap + 1};
  const auto &pair = model.pairs()[gap - (n - 1)];
  return {ConstraintKind::self_collision, pair.first, pair.second};
}
} // namespace neo::detail

namespace neo {
double Model::clearance(const Joints &q, const Scene &scene) const {
  if (!detail::valid_scene(scene))
    throw std::invalid_argument("Invalid sphere or scene capacity exceeded");
  return detail::gaps(*this, evaluate(q), scene).minimum();
}
double Model::sphere_clearance(const Joints &q, const Scene &scene) const {
  if (scene.empty() || !detail::valid_scene(scene))
    throw std::invalid_argument("Expected at least one valid sphere");
  const auto distances = detail::gaps(*this, evaluate(q), scene);
  // Both dimensions were validated. The first block has at most 8 * 9 entries.
  const auto count = static_cast<std::ptrdiff_t>(scene.size() * joints_.size());
  return *std::min_element(distances.values.begin(), distances.values.begin() + count);
}
} // namespace neo
