#pragma once
namespace scan_planner{
struct PlanningVisualization{
 using Ptr=std::shared_ptr<PlanningVisualization>;
 std::vector<Eigen::Vector3d> initial;
 size_t detours=0;
 void displayInitPathList(const std::vector<Eigen::Vector3d>& pts,double,int){initial=pts;}
 void displayAStarList(const std::vector<std::vector<Eigen::Vector3d>>& p,int){detours=p.size();}
};
}
