#pragma once
// Offline experiment. Longitudinal coordinate x in metres, extruded across y.
// XYZ use exactly the same degree-three time basis. Only Z poles are variables.
#include "time_spline.h"
#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace stair {
using Eigen::VectorXd;
using Eigen::MatrixXd;
using std::vector;

struct Config {
  double body = .40, window = .30, band = .08;
  double reach = .43, clearance = .16, step = .20;
  double degrees = 30., smooth = .25;
  double speed_xy = .90, speed = 1.90, acceleration = 1.50;
};

struct Step { double x, top; };
struct Terrain {
  double length, ramp;
  vector<Step> edges;
  double ground(double x) const {
    if (ramp) return ramp * std::min(length, std::max(0., x));
    double h = 0;
    for (auto e : edges) if (x >= e.x) h = e.top;
    return h;
  }
  // Evaluate the affine piece containing 'probe' at 'x'. This permits exact
  // Bernstein coefficient bounds even on either side of a discontinuity.
  double target(double probe, double x, const Config &c) const {
    if (ramp) return c.body + (probe > 0 && probe < length ? ramp*x : ground(probe));
    double sum = c.body, prev = 0;
    for (auto e : edges) {
      double u = probe <= e.x-c.window ? 0 : probe >= e.x+c.window ? 1 :
                 .5 + (x-e.x)/(2*c.window);
      sum += (e.top-prev)*u;
      prev = e.top;
    }
    return sum;
  }
  double lower(double probe, double x, const Config &c) const {
    const double a = probe - c.reach, b = probe + c.reach;
    if (ramp)
      return c.clearance + (b>0 && b<length ? ramp*(x+c.reach) : ground(b));
    double h = ground(a);
    for (auto e : edges) if (a <= e.x && e.x <= b) h = std::max(h, e.top);
    return h + c.clearance;
  }
  vector<double> breaks(const Config &c) const {
    vector<double> cuts{0, length, -c.reach, length-c.reach};
    for (auto e : edges) for (double d : {-c.window, c.window, -c.reach, c.reach, 0.})
      cuts.push_back(e.x + d);
    std::sort(cuts.begin(), cuts.end());
    return cuts;
  }
};

inline TimeSpline spline(const MatrixXd &p, const VectorXd &k) {
  return TimeSpline(p,k,3);
}

struct Result {
  std::string status = "not_solved";
  VectorXd z;
  double location = 0, excess = 0;
  int sweeps = 0;
};

// min (1/2) q'Hq - f'q subject to A q <= b. Eliminate six fixed poles.
// Hildreth dual coordinate descent with a growing working set. A pass can
// only return success after testing the full constraint set and KKT conditions.
class HeightQP {
  VectorXd fixed, f;
  MatrixXd H;
  vector<VectorXd> rows;
  vector<double> bounds;
  int n;
 public:
  explicit HeightQP(const VectorXd &anchors)
    : fixed(anchors), n(anchors.size()-6) {
    f = VectorXd::Zero(n);
    H = MatrixXd::Identity(n,n)*1e-10;
  }
  void cost(const VectorXd &b, double target, double weight) {
    auto a = b.segment(3,n);
    H.noalias() += weight * a * a.transpose();
    f.noalias() += weight * (target-b.dot(fixed)) * a;
  }
  void limit(const VectorXd &b, double value) {
    double rhs = value - b.dot(fixed);
    VectorXd a = b.segment(3,n);
    const double scale = a.norm();
    if (scale < 1e-10) {
      if (rhs < -1e-8) throw std::runtime_error("boundary_conflict");
      return;
    }
    rows.push_back(a / scale);
    bounds.push_back(rhs / scale);
  }
  void solve(Result &r) {
    auto ldlt = H.ldlt();
    if (ldlt.info()!=Eigen::Success || !ldlt.isPositive())
      throw std::runtime_error("factorization_failed");
    VectorXd q = ldlt.solve(f);
    vector<int> active;
    vector<VectorXd> directions;
    vector<double> dual;
    for (r.sweeps=0; r.sweeps<3000; ++r.sweeps) {
      double delta = 0;
      for (size_t i=0; i<active.size(); ++i) {
        int j = active[i];
        double step = std::max(-dual[i], rows[j].dot(q)-bounds[j]);
        dual[i] += step;
        q.noalias() -= step * directions[i];
        delta = std::max(delta, std::abs(step));
      }
      if (delta > 1e-9 && r.sweeps%16) continue;
      double violation = 0, complement = 0;
      int worst = -1;
      for (size_t i=0; i<rows.size(); ++i) {
        double g = rows[i].dot(q) - bounds[i];
        if (g > violation) { violation = g; worst = int(i); }
      }
      for (size_t i=0; i<active.size(); ++i)
        if (dual[i]>1e-9)
          complement = std::max(complement, std::abs(rows[active[i]].dot(q)-bounds[active[i]]));
      if (!q.allFinite()) throw std::runtime_error("non_finite");
      if (violation < 1e-8 && complement < 1e-8) {
        r.z = fixed;
        r.z.segment(3,n) = q;
        r.status = "ok";
        return;
      }
      if (worst >= 0 && std::find(active.begin(),active.end(),worst)==active.end()) {
        VectorXd d = ldlt.solve(rows[worst]);
        directions.push_back(d/rows[worst].dot(d));
        active.push_back(worst);
        dual.push_back(0.);
      }
    }
    r.status = "unresolved"; // Iteration limit alone is not a proof of infeasibility.
  }
};

// Split at velocity/acceleration zeros to get monotone x with monotone vx,
// then split at terrain breakpoints. A simple time grid can miss a stair edge.
inline vector<double> partition(TimeSpline &xy, const VectorXd &k,
                                const vector<double> &events) {
  auto v = xy.getDerivative(), acc = v.getDerivative();
  vector<double> t;
  for (int i=3; i<k.size()-4; ++i) t.push_back(k[i]-k[3]);
  t.push_back(k[k.size()-4]-k[3]);
  auto sort_unique = [&] {
    std::sort(t.begin(), t.end());
    t.erase(std::unique(t.begin(), t.end(), [](double x, double y){
      return y-x < 1e-9;
    }), t.end());
  };
  auto split = [&](TimeSpline &s, const vector<double> &levels) {
    int count = int(t.size());
    for (int i=1; i<count; ++i) {
      double x0=s.evaluateDeBoorT(t[i-1])[0], x1=s.evaluateDeBoorT(t[i])[0];
      for (auto level: levels) {
        if (level<=std::min(x0,x1) || level>=std::max(x0,x1)) continue;
        double a=t[i-1], b=t[i];
        for (int j=0; j<44; ++j) {
          double mid=(a+b)/2;
          if ((s.evaluateDeBoorT(mid)[0]<level)==(x0<x1)) a=mid;
          else b=mid;
        }
        t.push_back((a+b)/2);
      }
    }
    sort_unique();
  };
  split(acc,{0.});
  split(v,{0.});
  split(xy,events);
  // Subdivision tightens the sufficient control-hull inequalities.
  int count=int(t.size());
  for (int i=1; i<count; ++i) t.push_back((t[i]+t[i-1])/2);
  sort_unique();
  return t;
}

inline Result optimize(const MatrixXd &p, const VectorXd &k, const Terrain &g, const Config &c) {
  Result r;
  int n=p.cols();
  if (n<7 || p.rows()!=3 || k.size()!=n+4 || !p.allFinite() || !k.allFinite() ||
      (k.tail(n+3)-k.head(n+3)).minCoeff()<=0) throw std::invalid_argument("invalid spline");
  double prev=0;
  for (auto e:g.edges) {
    if (std::abs(e.top-prev)>c.step+1e-9) {
      r.status="step"; r.location=e.x; r.excess=std::abs(e.top-prev)-c.step;
      return r;
    }
    prev=e.top;
  }
  auto xy=spline(p,k);
  auto B=spline(MatrixXd::Identity(n,n),k);
  auto V=B.getDerivative(), A=V.getDerivative();
  VectorXd x=p.row(0).transpose();
  VectorXd anchors=VectorXd::Zero(n);
  // Complete platform-to-platform segment, zero vertical speed and
  // acceleration at both ends. Do not use these anchors for rolling joins.
  anchors.head(3).setConstant(g.ground(xy.evaluateDeBoorT(0)[0])+c.body);
  anchors.tail(3).setConstant(g.ground(xy.evaluateDeBoorT(xy.getTimeSum())[0])+c.body);
  HeightQP qp(anchors);
  auto cuts=partition(xy,k,g.breaks(c));
  double slope=std::tan(c.degrees*std::acos(-1.)/180.);
  double reachable_low=anchors[0], reachable_high=anchors[0];
  for (size_t i=1; i<cuts.size(); ++i) {
    double a=cuts[i-1], b=cuts[i], dt=b-a;
    double probe=xy.evaluateDeBoorT((a+b)/2)[0];
    VectorXd b0=B.evaluateDeBoorT(a), b3=B.evaluateDeBoorT(b);
    VectorXd v0=V.evaluateDeBoorT(a), v2=V.evaluateDeBoorT(b);
    VectorXd v1=2.*V.evaluateDeBoorT((a+b)/2)-.5*(v0+v2);
    const VectorXd poly[4]={b0, b0+dt*v0/3., b3-dt*v2/3., b3};
    // Test actual endpoint values first. For any two times, grade bounds
    // imply |delta(z)| <= tan(theta) * total longitudinal travel.
    for (const VectorXd *end : {&b0,&b3}) {
      double at=end->dot(x), ref=g.target(probe,at,c);
      double lo=ref-c.band, hi=ref+c.band;
      if (c.clearance>0) lo=std::max(g.lower(probe,at,c),lo);
      if (lo>hi+1e-8) {
        r.status="envelope"; r.location=at; r.excess=lo-hi; return r;
      }
      if (end==&b3) {
        double budget=slope*std::abs((b3-b0).dot(x));
        reachable_low-=budget;
        reachable_high+=budget;
      }
      reachable_low=std::max(reachable_low,lo);
      reachable_high=std::min(reachable_high,hi);
      if (reachable_low>reachable_high+1e-8) {
        r.status="grade"; r.location=at;
        r.excess=reachable_low-reachable_high;
        return r;
      }
    }
    for (const auto &row:poly) {
      double at=row.dot(x), ref=g.target(probe,at,c);
      qp.limit(row,ref+c.band);
      qp.limit(-row,-(ref-c.band));
      if (c.clearance>0) qp.limit(-row,-g.lower(probe,at,c));
    }
    double sign=(b3-b0).dot(x)<0 ? -1. : 1.;
    for (const auto *row:{&v0,&v1,&v2}) {
      double bound=slope*std::max(0.,sign*row->dot(x));
      qp.limit(*row,bound);
      qp.limit(-*row,bound);
    }
  }
  for (int i=3; i<=n; ++i) {
    VectorXd row=A.evaluateDeBoorT(k[i]-k[3]);
    double budget=c.acceleration*c.acceleration - (p.topRows(2)*row).squaredNorm();
    if (budget < -1e-8) {r.status="xy_acceleration"; return r;}
    double bound=std::sqrt(std::max(0.,budget));
    qp.limit(row,bound);
    qp.limit(-row,bound);
    if (i==n) break;
    // Fit by horizontal distance, not dwell time. Preserve the time basis.
    double dt=(k[i+1]-k[i])/20.;
    for (int j=0;j<20;++j) {
      double t=k[i]-k[3]+(j+.5)*dt;
      VectorXd row=B.evaluateDeBoorT(t);
      double at=row.dot(x);
      double ds=(p.topRows(2)*V.evaluateDeBoorT(t)).norm()*dt;
      qp.cost(row,g.target(at,at,c),ds);
    }
  }
  for (int i=1;i<n-1;++i) {
    VectorXd d=VectorXd::Zero(n);
    d.segment(i-1,3)<<1.,-2.,1.;
    qp.cost(d,0,c.smooth);
  }
  qp.solve(r);
  return r;
}
} // namespace stair
