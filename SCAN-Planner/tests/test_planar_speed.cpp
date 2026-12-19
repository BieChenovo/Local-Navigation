// Standalone numerical tests. Link with uniform_bspline.cpp and Eigen, no ROS.
#include "bspline_opt/uniform_bspline.h"
#include "plan_manage/planar_velocity.h"
#include <cassert>
#include <cmath>
#include <limits>

using scan_planner::UniformBspline;
using scan_planner::limitPlanarVelocity;

int main()
{
  constexpr double eps = 1e-10;
  for (int degrees = 0; degrees < 360; ++degrees)
  {
    const double theta = degrees * std::acos(-1.0) / 180.;
    const Eigen::Vector2d dir(std::cos(theta), std::sin(theta));
    for (double speed : {0., .45, .7, .75, 1.2})
      assert((limitPlanarVelocity(speed * dir, .75) - std::min(speed, .75) * dir).norm() < eps);
  }

  // Both horizontal components are below .6, their norm exceeds .6.
  Eigen::MatrixXd points(3, 7);
  for (int i = 0; i < points.cols(); ++i)
    points.col(i) = i * Eigen::Vector3d(.5, -.5, .2);
  UniformBspline line(points, 3, 1.);
  const double factor = std::hypot(.5, .5) / .60;
  assert(line.limitPlanarSpeed(.60));
  assert(std::abs(line.getInterval() - factor) < eps);
  assert(std::abs(line.getTimeSum() - 4 * factor) < eps);
  assert(std::abs(line.getDerivative().evaluateDeBoorT(0).head<2>().norm() - .60) < eps);

  // Rotated and curved path, including the complete Z profile, must be
  // identical at equal fractions of the old and new durations.
  points(0, 3) += .8;
  points(2, 4) -= .26;
  UniformBspline curve(points, 3, .4);
  Eigen::VectorXd knots = curve.getKnot();
  knots(4) += .15;
  curve.setKnot(knots);
  UniformBspline original = curve;
  assert(curve.limitPlanarSpeed(.60));
  auto velocity = curve.getDerivative();
  auto original_velocity = original.getDerivative();
  const double ratio = curve.getTimeSum() / original.getTimeSum();
  assert(ratio > 1.);
  for (int i = 0; i <= 1000; ++i)
  {
    const double t = original.getTimeSum() * i / 1000.;
    assert((curve.evaluateDeBoorT(t * ratio) - original.evaluateDeBoorT(t)).norm() < eps);
    auto v = velocity.evaluateDeBoorT(t * ratio);
    assert(v.head<2>().norm() <= .60 + eps);
    assert((v * ratio - original_velocity.evaluateDeBoorT(t)).norm() < eps);
  }
  assert(curve.limitPlanarSpeed(.60));
  assert(std::abs(curve.getTimeSum() - ratio * original.getTimeSum()) < eps);

  points.topRows(2).setZero();
  UniformBspline vertical(points, 3, .1);
  assert(vertical.limitPlanarSpeed(.60));
  assert(vertical.getInterval() == .1);
  assert(!vertical.limitPlanarSpeed(0.));
  assert(!vertical.limitPlanarSpeed(std::numeric_limits<double>::quiet_NaN()));
  knots(4) = knots(3);
  vertical.setKnot(knots);
  assert(!vertical.limitPlanarSpeed(.60));
}
