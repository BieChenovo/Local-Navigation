#pragma once

#include <cmath>
#include <Eigen/Core>

namespace scan_planner
{
// A single scale preserves the requested heading in any horizontal frame.
inline Eigen::Vector2d limitPlanarVelocity(const Eigen::Vector2d &velocity, double max_vxy)
{
  const double speed = std::hypot(velocity.x(), velocity.y());
  if (speed <= max_vxy)
    return velocity;
  return velocity * (max_vxy / speed);
}
} // namespace scan_planner
