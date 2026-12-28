#pragma once
#include <ros/ros.h>
#include <Eigen/Eigen>
#include <fstream>
#include <stdexcept>

// Static 5 cm surface voxels, 10 x 10 x 5 m centred on each subgoal start.
// Same discrete inflation offsets and dual-centre query as the project.
// No online ray fusion. Empty voxels outside the sampled surfaces are free.
class GridMap {
  std::vector<unsigned char> occ;
  Eigen::Vector3i lo;

  Eigen::Vector3i index(Eigen::Vector3d p) const {
    return (p*20.).array().floor().cast<int>().matrix()-lo;
  }
  static int addr(int i, int j, int k) {
    if (i<0 || i>=200 || j<0 || j>=200 || k<0 || k>=100) return -1;
    return (i*200+j)*100+k;
  }
  int occupied(Eigen::Vector3d p) const {
    auto i=index(p);
    int cell=addr(i.x(),i.y(),i.z());
    return cell<0 ? -1 : occ[cell];
  }

 public:
  using Ptr=std::shared_ptr<GridMap>;
  void initMap(ros::NodeHandle &) {}
  void load(const char *path, Eigen::Vector3d origin) {
    std::ifstream f(path);
    std::string line;
    if (!f) throw std::runtime_error("missing map");
    while (std::getline(f,line) && line!="DATA ascii") {}
    lo=(origin*20.).array().floor().cast<int>().matrix()-Eigen::Vector3i(100,100,50);
    occ.assign(4000000,0);
    double x,y,z;
    int count=0;
    while (f >> x >> y >> z) {
      const auto i=index({x,y,z});
      if (addr(i.x(),i.y(),i.z())<0) continue;
      ++count;
      for (int a=-4; a<=4; ++a)
        for (int b=-4; b<=4; ++b)
          if (a*a+b*b<25)
            for (int c=-2; c<=2; ++c) {
              int j=addr(i.x()+a,i.y()+b,i.z()+c);
              if (j>=0) occ[j]=1;
            }
    }
    if (!count) throw std::runtime_error("empty map");
  }
  double getResolution() const { return .05; }
  int getInflateOccupancy(Eigen::Vector3d p, double yaw) const {
    const Eigen::Vector3d delta(.18*cos(yaw),.18*sin(yaw),0);
    int a=occupied(p+delta);
    return a ? a : occupied(p-delta);
  }
};
