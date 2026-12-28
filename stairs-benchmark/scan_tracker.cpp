// Simulation only. No ROS transport, robot SDK or hardware command publisher.
#include "plan_manage/closed_loop_tracking.h"
#include "time_spline.h"

namespace {
struct Controller {
  stair::TimeSpline position, velocity;
  scan_planner::HeadingHold hold;
  scan_planner::TrackingParams params;
  double elapsed = 0;

  Controller(int n, const double *q, const double *k, const double *p)
      : position(Eigen::Map<const Eigen::MatrixXd>(q,3,n),
                 Eigen::Map<const Eigen::VectorXd>(k,n+4),3),
        velocity(position.getDerivative()),
        params{p[0],p[1],p[2],p[3],p[4],p[5],p[6],p[7]} {}
};
}

extern "C" {
void *tracker_new(int n, const double *poles, const double *knots, const double *params) {
  try {
    if (n<4 || n>2048 || !poles || !knots || !params) return nullptr;
    return new Controller(n,poles,knots,params);
  } catch (...) { return nullptr; }
}

void tracker_free(void *ptr) { delete static_cast<Controller *>(ptr); }

int tracker_step(void *ptr, double dt, double x, double y, double z, double yaw, double *out) {
  try {
    if (!ptr || !out) return -1;
    auto &c=*static_cast<Controller *>(ptr);
    const auto result=scan_planner::trackStep(c.position,c.velocity,c.position.getTimeSum(),
        Eigen::Vector3d(x,y,z),yaw,dt,c.params,c.elapsed,c.hold);
    Eigen::Vector3d ref=c.position.evaluateDeBoorT(c.elapsed);
    out[0]=result.body_velocity.x();
    out[1]=result.body_velocity.y();
    out[2]=result.yaw_rate;
    out[3]=c.elapsed;
    for (int i=0;i<3;++i) out[4+i]=ref[i];
    return result.frozen ? 1 : result.finished ? 2 : 0;
  } catch (...) { return -1; }
}
}
