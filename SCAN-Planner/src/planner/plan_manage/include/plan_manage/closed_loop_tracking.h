#pragma once
#include <algorithm>
#include <cmath>
#include "plan_manage/heading_hold.h"
#include "plan_manage/planar_velocity.h"

namespace scan_planner {
struct TrackingParams {
  double time_forward, heading_error_threshold, heading_resume_threshold;
  double kp_pos, kp_yaw, max_vxy, max_vyaw, finish_dist;
};

struct TrackingOutput {
  Eigen::Vector2d body_velocity;
  double yaw_rate;
  bool frozen;
  bool finished;
};

// Shared by the ROS timer and the Isaac Lab simulation. Caller owns liveness,
// time and the heading latch. Keep the latch across rolling replans.
template <typename Spline>
TrackingOutput trackStep(Spline &position, Spline &velocity, double duration,
                         const Eigen::Vector3d &odom, double yaw, double dt,
                         const TrackingParams &p, double &elapsed, HeadingHold &hold) {
  if (dt < 0.0 || dt > 0.2) dt = 0.0;
  const double t = std::min(elapsed, duration);
  const double look = std::min(duration, t + p.time_forward);
  Eigen::Vector3d dir = position.evaluateDeBoorT(look) - position.evaluateDeBoorT(t);
  if (dir.head<2>().squaredNorm() < 1e-4)
    dir = velocity.evaluateDeBoorT(t);
  const double desired = dir.head<2>().squaredNorm() < 1e-4 ?
                         yaw : std::atan2(dir.y(), dir.x());
  double error = desired-yaw;
  while (error > M_PI) error -= 2.0*M_PI;
  while (error < -M_PI) error += 2.0*M_PI;
  const double omega = std::max(-p.max_vyaw, std::min(p.max_vyaw, p.kp_yaw*error));
  if (hold.update(error, p.heading_error_threshold, p.heading_resume_threshold))
    return {Eigen::Vector2d::Zero(), omega, true, false};

  elapsed = std::min(duration, elapsed+dt);
  const Eigen::Vector3d ref = position.evaluateDeBoorT(elapsed);
  const Eigen::Vector3d ff = velocity.evaluateDeBoorT(elapsed);
  const Eigen::Vector2d delta = ref.head<2>() - odom.head<2>();
  if (elapsed >= duration && delta.norm() < p.finish_dist)
    return {Eigen::Vector2d::Zero(), 0.0, false, true};

  const Eigen::Vector2d world = limitPlanarVelocity(ff.head<2>() + p.kp_pos*delta, p.max_vxy);
  const double c = std::cos(yaw), s = std::sin(yaw);
  return {Eigen::Vector2d(c*world.x()+s*world.y(), -s*world.x()+c*world.y()),
          omega, false, false};
}
} // namespace scan_planner
