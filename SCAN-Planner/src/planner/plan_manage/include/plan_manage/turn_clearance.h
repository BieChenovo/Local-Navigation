#pragma once

#include <cmath>
#include <cstdint>
#include <vector>

namespace scan_planner {
namespace turn {
enum Cell : std::uint8_t { UNKNOWN = 0, CLEAR = 1, BLOCKED = 2, OUTSIDE = 3 };

struct Column {
  double x, y;  // grid column centre, relative to body centre, world axes
  Cell state;
};

inline bool covered(double x, double y, double dx, double dy, double radius) {
  // Squared distance to the nearer of the two cylinder centres.
  return x*x + y*y + dx*dx + dy*dy - 2*std::abs(x*dx + y*dy) <= radius*radius;
}

// Query the same inflated map as SCAN. In addition, refuse previously
// unobserved columns newly swept by the robot. The current body hides its
// own volume, but never exempt an occupied cell inside that volume.
template <typename Inflated, typename Bins>
void classify(const std::vector<Column>& columns, double radius, double offset,
              double current_yaw, Inflated inflated, Bins& bins) {
  const double dx = offset * std::cos(current_yaw), dy = offset * std::sin(current_yaw);
  std::vector<Column> hazards;
  for (const auto& c : columns) {
    if (c.state == CLEAR || (c.state == UNKNOWN && covered(c.x, c.y, dx, dy, radius)))
      continue;
    hazards.push_back(c);
  }
  constexpr double degree = 3.14159265358979323846 / 180.;
  // The two cylinders exchange places after a half turn.
  for (int i = 0; i < 180; ++i) {
    const double yaw = i * degree;
    const int occupancy = inflated(yaw);
    Cell state = occupancy < 0 ? OUTSIDE : (occupancy ? BLOCKED : CLEAR);
    const double x = offset * std::cos(yaw), y = offset * std::sin(yaw);
    for (const auto& c : hazards) {
      if (state == BLOCKED || state == OUTSIDE) break;
      if (covered(c.x, c.y, x, y, radius + offset * degree * 0.5)) state = c.state;
    }
    bins[i] = bins[i + 180] = state;
  }
}
}  // namespace turn
}  // namespace scan_planner
