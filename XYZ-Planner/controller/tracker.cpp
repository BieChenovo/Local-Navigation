// In-process trajectory tracking. No ROS transport, robot SDK or hardware command publisher.
#include "plan_manage/closed_loop_tracking.h"
#include "time_spline.h"
#include <vector>

namespace {
// One time axis across SCAN subgoals. Keep lookahead, the heading latch
// and terminal braking in trackStep, including when crossing a segment.
struct Sequence {
  std::vector<xyz::TimeSpline> pieces;
  double duration = 0;

  void append(xyz::TimeSpline spline) {
    duration += spline.getTimeSum();
    pieces.push_back(std::move(spline));
  }

  Eigen::VectorXd evaluateDeBoorT(double t) const {
    for (const auto &piece : pieces) {
      if (t <= piece.getTimeSum()) return piece.evaluateDeBoorT(t);
      t -= piece.getTimeSum();
    }
    return pieces.back().evaluateDeBoorT(pieces.back().getTimeSum());
  }
};

struct Controller {
  Sequence position, velocity;
  scan_planner::HeadingHold hold;
  scan_planner::TrackingParams params;
  double elapsed = 0;

  explicit Controller(scan_planner::TrackingParams p) : params(p) {}

  Controller(int n, const double *q, const double *k, const double *p)
      : params{p[0],p[1],p[2],p[3],p[4],p[5],p[6],p[7]} {
    append(n,q,k);
  }

  void append(int n, const double *q, const double *k) {
    xyz::TimeSpline curve(Eigen::Map<const Eigen::MatrixXd>(q,3,n),
                            Eigen::Map<const Eigen::VectorXd>(k,n+4),3);
    velocity.append(curve.getDerivative());
    position.append(std::move(curve));
  }
};
}

extern "C" {
void *tracker_new(int n, const double *poles, const double *knots, const double *params) {
  try {
    if (n<4 || n>2048 || !poles || !knots || !params) return nullptr;
    return new Controller(n,poles,knots,params);
  } catch (...) { return nullptr; }
}

int tracker_append(void *ptr, int n, const double *q, const double *k) {
  try {
    if (!ptr || n<4 || n>2048 || !q || !k) return -1;
    static_cast<Controller *>(ptr)->append(n,q,k);
    return 0;
  } catch (...) { return -1; }
}

// Only reset the local spline clock. Build before swapping so malformed
// replacements cannot clear the active path or the heading hysteresis.
int tracker_replace(void *ptr, int n, const double *q, const double *k) {
  try {
    if (!ptr || n<4 || n>2048 || !q || !k) return -1;
    auto &current = *static_cast<Controller *>(ptr);
    Controller next(current.params);
    next.hold = current.hold;
    next.append(n,q,k);
    current = std::move(next);
    return 0;
  } catch (...) { return -1; }
}

void tracker_free(void *ptr) { delete static_cast<Controller *>(ptr); }

int tracker_step(void *ptr, double dt, double x, double y, double z, double yaw, double *out) {
  try {
    if (!ptr || !out) return -1;
    auto &c=*static_cast<Controller *>(ptr);
    const auto result=scan_planner::trackStep(c.position,c.velocity,c.position.duration,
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
