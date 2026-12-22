// SPDX-License-Identifier: MIT
#include "detail.hpp"

#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace neo::detail {

void Problem::add(const Joints &a, double b, Constraint tag) {
  if (count >= max_rows)
    throw std::length_error("QP row capacity exceeded");
  rows[count++] = {a, b, tag};
}

namespace {
constexpr int iteration_budget = 100;
constexpr double feasibility_tolerance = 1e-8;
constexpr double kkt_tolerance = 1e-5;

double residual(const Problem &p, const Solution &s) {
  Joints stationarity = p.h * s.x + p.f;
  double worst = 0;
  for (int i = 0; i < p.count; ++i)
    worst = std::max(worst, p.rows[i].a.dot(s.x) - p.rows[i].b);
  for (int i = 0; i < s.multipliers.size(); ++i) {
    const auto &row = p.rows[s.active[i]];
    const double multiplier = s.multipliers[i];
    stationarity += row.a * multiplier;
    const double complementarity = std::abs(multiplier * (row.a.dot(s.x) - row.b));
    if (!std::isfinite(complementarity))
      return std::numeric_limits<double>::infinity();
    worst = std::max({worst, -multiplier, complementarity});
  }
  return std::max(stationarity.norm(), worst);
}

bool valid(const Problem &p) {
  if (p.h.rows() != p.h.cols() || !p.f.size() || p.h.rows() != p.f.size() || !p.h.allFinite() ||
      !p.f.allFinite() || !p.h.isApprox(p.h.transpose()))
    return false;
  for (int i = 0; i < p.count; ++i) {
    const auto &row = p.rows[i];
    if (row.a.size() != p.f.size() || !row.a.allFinite() || !std::isfinite(row.b))
      return false;
  }
  return true;
}
} // namespace

// Dual active set for min 1/2 x' H x + f' x, subject to A x <= b.
// A partial step drops a blocking row. Its successor keeps the accumulated
// multiplier for the pending row even if several rows leave before it enters.
Solution solve(const Problem &p) {
  Solution s;
  if (!valid(p))
    return s;
  const Eigen::LLT<Matrix> factor(p.h);
  if (factor.info() != Eigen::Success)
    return s;
  s.x = factor.solve(-p.f);

  std::array<bool, max_rows> active{};
  Matrix directions(p.h.rows(), p.h.rows());
  int size = 0;
  for (;;) {
    int entering = -1;
    double violation = feasibility_tolerance;
    if (!s.x.allFinite() || !s.multipliers.allFinite())
      return s;
    for (int i = 0; i < p.count; ++i) {
      const auto &row = p.rows[i];
      const double value = row.a.dot(s.x) - row.b;
      if (!std::isfinite(value))
        return s;
      if (!active[i] && value > violation) {
        entering = i;
        violation = value;
      }
    }
    if (entering < 0) {
      s.kkt = residual(p, s);
      if (s.kkt < kkt_tolerance)
        s.status = Status::ok;
      return s;
    }

    const auto &row = p.rows[entering];
    const Joints direction = factor.solve(row.a);
    double pending = 0;
    for (;;) {
      if (s.iterations >= iteration_budget) {
        s.status = Status::iteration_limit;
        return s;
      }
      ++s.iterations;
      Joints z = direction;
      Joints weights(size);
      if (size > 0) {
        // Only the active rows contribute to this small Schur complement.
        Matrix schur(size, size);
        Joints rhs(size);
        for (int i = 0; i < size; ++i) {
          const auto &a = p.rows[s.active[i]].a;
          rhs[i] = a.dot(direction);
          for (int j = 0; j < size; ++j)
            schur(i, j) = a.dot(directions.col(j));
        }
        const Eigen::LLT<Matrix> subset(schur);
        if (subset.info() != Eigen::Success)
          return s;
        weights = subset.solve(rhs);
        if (!weights.allFinite())
          return s;
        for (int i = 0; i < size; ++i)
          z -= directions.col(i) * weights[i];
      }

      double bound = std::numeric_limits<double>::infinity();
      int blocker = -1;
      for (int i = 0; i < size; ++i) {
        if (weights[i] > 1e-10 && s.multipliers[i] / weights[i] < bound) {
          bound = s.multipliers[i] / weights[i];
          blocker = i;
        }
      }
      const double denom = row.a.dot(z);
      const double full = size < p.h.rows() && denom > 1e-12
                              ? std::max(0.0, (row.a.dot(s.x) - row.b) / denom)
                              : std::numeric_limits<double>::infinity();
      const double step = std::min(bound, full);
      if (!std::isfinite(step)) {
        s.status = Status::infeasible;
        return s;
      }
      pending += step;
      s.x -= step * z;
      for (int i = 0; i < size; ++i)
        s.multipliers[i] = std::max(0.0, s.multipliers[i] - step * weights[i]);

      if (full <= bound) {
        active[entering] = true;
        s.active[size] = entering;
        directions.col(size) = direction;
        s.multipliers.conservativeResize(size + 1);
        s.multipliers[size++] = pending;
        break;
      }
      active[s.active[blocker]] = false;
      --size;
      for (int i = blocker; i < size; ++i) {
        s.active[i] = s.active[i + 1];
        directions.col(i) = directions.col(i + 1);
        s.multipliers[i] = s.multipliers[i + 1];
      }
      s.multipliers.conservativeResize(size);
    }
  }
}
} // namespace neo::detail
