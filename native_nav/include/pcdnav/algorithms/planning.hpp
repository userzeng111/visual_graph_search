#pragma once

#include "pcdnav/model/costmap.hpp"
#include "pcdnav/model/planning.hpp"

namespace pcdnav {

bool isPoseFree(const Costmap& cm,const Vehicle& vehicle,const PathPoint& pose);
std::vector<PathPoint> planGridAStar(const Costmap& cm,double sx,double sy,double gx,double gy);
// 自动端点只从可容纳整车任意朝向的保守区域选取；航向仍留空，由调用方按相邻点推导。
bool autoGoals(const Costmap& cm,const Vehicle& vehicle,PathPoint& start,PathPoint& goal);
std::vector<WaypointCheck> checkWaypoints(const Costmap& cm,const Vehicle& vehicle,const std::vector<PathPoint>& waypoints,const PlannerOptions& options);
PlanResult planWaypoints(const Costmap& cm,const Vehicle& vehicle,const std::vector<PathPoint>& waypoints,const PlannerOptions& options);

} // namespace pcdnav
