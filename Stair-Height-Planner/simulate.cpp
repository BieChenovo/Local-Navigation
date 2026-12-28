// stdin/stdout adapter for the offline Python test runner. No ROS dependency.
#include "height_qp.h"
#include <iomanip>
#include <iostream>
using namespace stair;

int main() {
  int n, count;
  Terrain g;
  Config c;
  if (!(std::cin>>n>>g.length>>g.ramp>>count>>c.degrees>>c.clearance>>c.step>>c.smooth>>c.band)
      || n<7 || n>2048 || count<0 || count>4096) return 2;
  g.edges.resize(count);
  for (auto &e:g.edges) std::cin>>e.x>>e.top;
  MatrixXd p(3,n);
  VectorXd k(n+4);
  for (int i=0;i<n;++i) std::cin>>p(0,i)>>p(1,i)>>p(2,i);
  for (int i=0;i<n+4;++i) std::cin>>k[i];
  if (!std::cin) return 2;
  Result r;
  try { r=optimize(p,k,g,c); }
  catch (const std::runtime_error &e) { r.status=e.what(); }
  std::cout<<std::setprecision(15)<<r.status<<" "<<r.location<<" "<<r.excess<<" "<<r.sweeps<<"\n";
  auto base=spline(p,k);
  if (r.status=="ok") {
    p.row(2)=r.z.transpose();
    std::cout<<r.z.transpose();
  }
  std::cout<<"\n";
  auto test=spline(p,k);
  auto bv=base.getDerivative(), ba=bv.getDerivative();
  auto tv=test.getDerivative(), ta=tv.getDerivative();
  if (test.getKnot()!=base.getKnot() ||
      test.getControlPoint().topRows(2)!=base.getControlPoint().topRows(2)) return 3;
  for (int i=0;i<=2000;++i) {
    double t=base.getTimeSum()*i/2000.;
    Eigen::Vector3d pos=base.evaluateDeBoorT(t), vel=bv.evaluateDeBoorT(t), acc=ba.evaluateDeBoorT(t);
    Eigen::Vector3d alt=test.evaluateDeBoorT(t), dv=tv.evaluateDeBoorT(t), da=ta.evaluateDeBoorT(t);
    if (!alt.allFinite() || !dv.allFinite() || !da.allFinite() ||
        alt.head<2>()!=pos.head<2>() || vel.head<2>()!=dv.head<2>()) return 4;
    std::cout<<t<<" "<<pos.x()<<" "<<pos.y()<<" "<<vel.x()<<" "<<vel.y()<<" "
             <<pos.z()<<" "<<vel.z()<<" "<<acc.norm()<<" "
             <<alt.z()<<" "<<dv.z()<<" "<<da.norm()<<"\n";
  }
}
