#pragma once

#include "pcdnav/model/options.hpp"
#include <array>
#include <string>
#include <vector>

namespace pcdnav {

struct PathPoint { double x=0,y=0,yaw=0,z=0; };
enum class LowObstaclePolicy { PreferAvoid, Forbid, Allow };
struct PlannerOptions {
  std::string planner="hybrid";
  LowObstaclePolicy low_obstacle_policy=LowObstaclePolicy::PreferAvoid;
  bool allow_reverse=false,smooth=true;
  int heading_bins=48,max_expansions=150000;
  double step_size=.35,time_limit_s=6,goal_tolerance=.3,snap_distance=2;
};
struct WaypointCheck {
  // requested 的 yaw 是用于预览的偏好朝向，是否由用户指定以 explicit_yaw 为准。
  PathPoint requested,accepted;
  bool valid=false,requested_valid=false,explicit_yaw=false;
  bool low_obstacle_required=false; // 接受位姿仅在允许低障时有效，不等同无障碍。
  std::string reason;
  std::vector<std::array<int,2>> blocked_cells; // 原始足迹冲突格，按行、列记录。
};
struct PlanResult {
  bool success=false,fallback=false;
  bool low_obstacle_used=false,low_obstacle_relaxed=false;
  std::string preference_message; // 优先避让阶段的失败/预算原因，不能冒称全图无路。
  std::string message;
  int failed_segment=-1,failed_waypoint=-1;
  std::vector<PathPoint> path,waypoints;
  std::vector<WaypointCheck> checks;
};

} // namespace pcdnav
