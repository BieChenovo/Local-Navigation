// CPU simulation only. Link the repository's SCAN solver directly, without ROS.
#include <ros/ros.h>
#include <traj_utils/src/polynomial_traj.cpp>
#include <bspline_opt/src/uniform_bspline.cpp>
#include <path_searching/src/dyn_a_star.cpp>
#include <bspline_opt/src/bspline_optimizer.cpp>
#include <plan_manage/src/planner_manager.cpp>

int main(int argc, char **argv) {
  if (argc != 4) return 2;
  ros::NodeHandle nh;
  scan_planner::SCANPlannerManager manager;
  auto vis = std::make_shared<scan_planner::PlanningVisualization>();
  manager.initPlanModules(nh, vis);
  std::ifstream in(argv[2]);
  std::ofstream out(argv[3]);
  out << std::setprecision(17);
  using V = Eigen::Vector3d;
  V p, v, target, velocity;
  if (!(in >> p.x() >> p.y() >> p.z() >> v.x() >> v.y() >> v.z())) return 2;
  while (in >> target.x() >> target.y() >> target.z()
            >> velocity.x() >> velocity.y() >> velocity.z()) {
    manager.grid_map_->load(argv[1], p);
    if (!manager.reboundReplan(p, v, V::Zero(), target, velocity, true, false, true)) {
      out << "rejected\n";
      break;
    }
    auto &curve = manager.local_data_.position_traj_;
    auto q = curve.getControlPoint();
    out << "knots " << curve.getKnot().transpose() << "\n";
    for (int i=0; i<q.cols(); ++i) out << "Q " << q.col(i).transpose() << "\n";
    p = target;
    v = velocity;
  }
  return out.good() ? 0 : 2;
}
