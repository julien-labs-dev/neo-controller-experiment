// SPDX-License-Identifier: MIT
#include "check.hpp"
#include "detail.hpp"
#include <Eigen/LU>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <random>

using namespace neo;
using namespace neo::detail;

namespace {
// Independent small-problem oracle: enumerate possible active subsets in 2D
// and solve their full saddle-point systems instead of using the dual algorithm.
Joints enumerate(const Problem &p) {
  Eigen::Vector2d optimum = Eigen::Vector2d::Zero();
  double best = std::numeric_limits<double>::infinity();
  for (int i = -1; i < p.count; ++i) {
    for (int j = i; j < p.count; ++j) {
      if (i == j && i >= 0)
        continue;
      const int n = 2 + (i >= 0) + (j >= 0);
      Eigen::MatrixXd k = Eigen::MatrixXd::Zero(n, n);
      Eigen::VectorXd rhs(n);
      k.topLeftCorner<2, 2>() = p.h;
      rhs.head<2>() = -p.f;
      int next = 2;
      for (int index : {i, j}) {
        if (index < 0)
          continue;
        k.block<2, 1>(0, next) = p.rows[index].a;
        k.block<1, 2>(next, 0) = p.rows[index].a.transpose();
        rhs[next++] = p.rows[index].b;
      }
      const Eigen::FullPivLU<Eigen::MatrixXd> factor(k);
      if (!factor.isInvertible())
        continue;
      const Eigen::VectorXd y = factor.solve(rhs);
      const Eigen::Vector2d x = y.head<2>();
      bool feasible = true;
      for (int row = 0; row < p.count; ++row)
        feasible = feasible && p.rows[row].a.dot(x) <= p.rows[row].b + 1e-9;
      const double cost = x.dot(.5 * p.h * x + p.f);
      if (feasible && cost < best) {
        best = cost;
        optimum = x;
      }
    }
  }
  CHECK(std::isfinite(best));
  return optimum;
}

// Construct strictly convex QPs from a known primal-dual optimum. Unlike a
// comparison with the JS implementation, this also exercises full-rank active
// sets, arbitrary constraint order and rows that are almost parallel.
void manufactured_optima() {
  std::mt19937 rng(89);
  std::uniform_real_distribution<double> draw(-1, 1);
  double worst = 0;
  for (int sample = 0; sample < 400; ++sample) {
    const int n = 6 + sample % 4;
    const int active = (sample / 4) % (n + 1);
    Matrix basis(n, n);
    Joints optimum(n);
    for (int i = 0; i < n; ++i) {
      optimum[i] = draw(rng);
      for (int j = 0; j < n; ++j)
        basis(i, j) = draw(rng);
    }
    Problem p;
    p.h = basis.transpose() * basis + .25 * Matrix::Identity(n, n);
    p.f = -p.h * optimum;
    for (int i = 0; i < active; ++i) {
      Joints a = Joints::Unit(n, i);
      for (int j = 0; j < n; ++j)
        a[j] += .08 * draw(rng);
      const double multiplier = .1 + std::abs(draw(rng));
      p.f -= a * multiplier;
      p.add(a, a.dot(optimum));
      a[(i + 1) % n] += .00002;
      p.add(a, a.dot(optimum) + .0001);
    }
    for (int i = 0; i < 25; ++i) {
      Joints a(n);
      for (double &value : a)
        value = draw(rng);
      p.add(a, a.dot(optimum) + .01 + std::abs(draw(rng)));
    }
    std::shuffle(p.rows.begin(), p.rows.begin() + p.count, rng);
    const auto answer = solve(p);
    CHECK(answer.status == Status::ok);
    CHECK(answer.multipliers.size() == active);
    CHECK(answer.kkt < 1e-8);
    worst = std::max(worst, (answer.x - optimum).norm());
  }
  CHECK(worst < 1e-7);
  std::cout << "400 known optima (6 to 9 axes). Max solution error " << worst << '\n';
}
} // namespace

int main() {
  manufactured_optima();
  Problem p;
  p.h = Matrix::Identity(2, 2);
  p.f = Eigen::Vector2d(-4, 1);
  p.add(Eigen::Vector2d(1, 0), 1);
  p.add(Eigen::Vector2d(1, 0), 1);
  p.add(Eigen::Vector2d(0, -1), 0);
  const auto bound = solve(p);
  CHECK(bound.status == Status::ok);
  CHECK((bound.x - Eigen::Vector2d(1, 0)).norm() < 1e-12);
  p.add(Eigen::Vector2d(-1, 0), -2);
  CHECK(solve(p).status == Status::infeasible);
  p.h(0, 0) = -1;
  CHECK(solve(p).status == Status::numerical_error);

  std::mt19937 random(17);
  std::uniform_real_distribution<double> draw(-1, 1);
  int drops = 0;
  double largest = 0;
  for (int sample = 0; sample < 400; ++sample) {
    Problem trial;
    Eigen::Matrix2d design;
    design << draw(random), draw(random), draw(random), draw(random);
    trial.h = design.transpose() * design + .2 * Eigen::Matrix2d::Identity();
    trial.f = Eigen::Vector2d(draw(random) * 4, draw(random) * 4);
    for (int i = 0; i < 7; ++i)
      trial.add(Eigen::Vector2d(draw(random), draw(random)), std::abs(draw(random)) + .01);
    const auto answer = solve(trial);
    CHECK(answer.status == Status::ok);
    CHECK(answer.kkt < 1e-8);
    if (answer.iterations > answer.multipliers.size())
      ++drops;
    largest = std::max(largest, (answer.x - enumerate(trial)).norm());
  }
  CHECK(largest < 1e-7);
  CHECK(drops > 0);
  std::cout << "400 QPs, " << drops << " with a blocking constraint. Max oracle error " << largest
            << '\n';
}
