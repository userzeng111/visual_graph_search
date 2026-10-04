#pragma once

#include "pcdnav/model/options.hpp"
#include "pcdnav/model/planning.hpp"

namespace pcdnav {

// 每次调用独立持有配置和入口参数；不缓存进程级选项。
struct PipelineRequest {
  PipelineOptions opt;
  PlannerOptions planner;
  std::string pcd,maps="PCD/maps",name,out,shots,png;
  bool help=false,debug=false,embedded=false,auto_goals=false,cost_only=false;
  bool has_start=false,has_goal=false,has_inspect=false,native_output=false;
  PathPoint start,goal,inspect;
  std::vector<PathPoint> via;
  std::vector<double> roi;
};

} // namespace pcdnav
