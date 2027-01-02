#pragma once
// Process-local replacements for ROS clock and parameters. No transport.
#include <chrono>
#include <cmath>
#include <cstdio>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <string>
#include <vector>

#define ROS_ERROR(...) fprintf(stderr, __VA_ARGS__)
#define ROS_WARN(...) fprintf(stderr, __VA_ARGS__)
#define ROS_WARN_STREAM(x) do { std::cerr << x << std::endl; } while (false)
namespace ros {
struct Time {
  double t = 0;
  static Time now() {
    return {std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch()).count()};
  }
  Time operator-(Time b) const { return {t-b.t}; }
  Time operator+(Time b) const { return {t+b.t}; }
  double toSec() const { return t; }
};
using Duration = Time;

// GO2_* values come from the same launch files as the XYZ solver.
struct NodeHandle {
  void param(std::string key, double &value, double) {
    static const std::map<std::string,double> values = {
        {"lambda_smooth",1}, {"lambda_collision",100}, {"lambda_feasibility",.1},
        {"lambda_fitness",1}, {"dist0",.2}, {"max_vel",GO2_MAX_VEL}, {"max_acc",GO2_MAX_ACC},
        {"max_jerk",4}, {"control_points_distance",.2}, {"planning_horizon",3.5},
        {"feasibility_tolerance",GO2_FEASIBILITY_TOLERANCE},
        {"vel_tolerance",GO2_VEL_TOLERANCE}, {"acc_tolerance",GO2_ACC_TOLERANCE}};
    value = values.at(key.substr(key.find("/")+1));
  }
  void param(std::string, int &value, int fallback) { value=fallback; }
};
}  // namespace ros
