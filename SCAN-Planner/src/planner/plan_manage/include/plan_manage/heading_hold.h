#pragma once

#include <cmath>

namespace scan_planner
{
// Keep the turn state across rolling replans. Reset it when tracking is disarmed.
class HeadingHold
{
public:
  static bool valid(double enter, double resume)
  {
    return std::isfinite(enter) && std::isfinite(resume) &&
           resume > 0.0 && resume <= enter;
  }

  bool update(double yaw_error, double enter, double resume)
  {
    rotating_ = std::abs(yaw_error) > (rotating_ ? resume : enter);
    return rotating_;
  }

  void reset() { rotating_ = false; }

private:
  bool rotating_ = false;
};
} // namespace scan_planner
