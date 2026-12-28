#pragma once
#include <Eigen/Core>
#include <algorithm>
#include <stdexcept>
#include <utility>

namespace stair {
// Vector-valued B-spline. Columns store control points. The supplied knots
// include the exterior knots and are never refitted or rescaled.
class TimeSpline {
  Eigen::MatrixXd points_;
  Eigen::VectorXd knots_;
  int degree_;

 public:
  TimeSpline(Eigen::MatrixXd points, Eigen::VectorXd knots, int degree)
      : points_(std::move(points)), knots_(std::move(knots)), degree_(degree) {
    if (degree < 0 || points_.cols() <= degree ||
        knots_.size() != points_.cols()+degree+1 ||
        !points_.allFinite() || !knots_.allFinite())
      throw std::invalid_argument("invalid B-spline data");
    for (int i=1; i<knots_.size(); ++i)
      if (knots_[i] <= knots_[i-1])
        throw std::invalid_argument("expected strictly increasing time knots");
  }
  const Eigen::MatrixXd &getControlPoint() const { return points_; }
  const Eigen::VectorXd &getKnot() const { return knots_; }
  double getTimeSum() const { return knots_[points_.cols()] - knots_[degree_]; }

  Eigen::VectorXd evaluateDeBoorT(double seconds) const {
    const double t = std::min(knots_[points_.cols()],
                              knots_[degree_]+std::max(0.,seconds));
    const double *first = knots_.data();
    const int span = int(std::lower_bound(first+degree_+1,first+points_.cols(),t)-first)-1;
    Eigen::MatrixXd tmp = points_.middleCols(span-degree_,degree_+1);
    for (int level=1; level<=degree_; ++level) {
      for (int j=degree_; j>=level; --j) {
        const int left = span-degree_+j;
        const int right = span+j-level+1;
        const double w = (t-knots_[left])/(knots_[right]-knots_[left]);
        tmp.col(j) = (1.-w)*tmp.col(j-1) + w*tmp.col(j);
      }
    }
    return tmp.col(degree_);
  }

  TimeSpline getDerivative() const {
    if (!degree_) throw std::logic_error("constant spline");
    Eigen::MatrixXd next(points_.rows(),points_.cols()-1);
    for (int i=0; i<next.cols(); ++i) {
      const double scale = degree_/(knots_[i+degree_+1]-knots_[i+1]);
      next.col(i) = scale*(points_.col(i+1)-points_.col(i));
    }
    return TimeSpline(std::move(next),knots_.segment(1,knots_.size()-2),degree_-1);
  }
};
} // namespace stair
