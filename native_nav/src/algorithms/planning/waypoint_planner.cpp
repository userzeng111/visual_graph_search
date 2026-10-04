#include "pcdnav/algorithms/planning.hpp"
#include "detail/planning.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>
#include <utility>
#include <vector>
namespace pcdnav {
namespace {
using namespace algorithm_detail;
std::vector<WaypointCheck> buildWaypointChecks(
    const Costmap& cm, const Vehicle& vehicle,
    const std::vector<PathPoint>& waypoints, const PlannerOptions& options,
    const VehicleTraversal& traversal, const VehicleTraversal& strict) {
  std::vector<WaypointCheck> checks;
  checks.reserve(waypoints.size());
  for (size_t i = 0; i < waypoints.size(); ++i) {
    WaypointCheck check;
    check.requested = waypoints[i];
    PathPoint& pose = check.requested;
    check.explicit_yaw = std::isfinite(pose.yaw);
    if (!check.explicit_yaw) {
      if (i + 1 < waypoints.size()) {
        pose.yaw = std::atan2(waypoints[i + 1].y - pose.y,
                              waypoints[i + 1].x - pose.x);
      } else if (i > 0) {
        pose.yaw = std::atan2(pose.y - waypoints[i - 1].y,
                              pose.x - waypoints[i - 1].x);
      } else {
        pose.yaw = 0.0;
      }
    }
    pose.yaw = std::isfinite(pose.yaw) ? normalizeYaw(pose.yaw) : 0.0;
    pose = poseWithGround(cm, pose);
    check.accepted = pose;
    check.requested_valid = strict.poseFree(vehicle, pose, &check.blocked_cells);
    check.valid = snapPose(cm, vehicle, pose, options, check.explicit_yaw,
                           traversal, check.accepted);
    check.low_obstacle_required = check.valid && !strict.poseFree(
        vehicle, check.accepted);
    if (!hasMapStorage(cm)) {
      check.reason = "代价地图数据不完整";
    } else if (!std::isfinite(pose.x) || !std::isfinite(pose.y)) {
      check.reason = "路径点坐标不是有限数值";
    } else if (!std::isfinite(options.snap_distance) || options.snap_distance < 0.0) {
      check.reason = "吸附距离必须是非负有限数值";
    } else if (!check.valid) {
      std::ostringstream stream;
      stream << "在 " << options.snap_distance << " 米内"
             << (check.explicit_yaw ? "保持指定朝向" : "检查离散朝向")
             << "未找到完整车辆足迹和净空均有效的位姿";
      check.reason = stream.str();
    } else if (check.low_obstacle_required) {
      check.reason = "完整车辆足迹仅在允许低障通行时有效";
    } else if (check.requested_valid) {
      check.reason = "原始位姿通过整车足迹和净空检查";
    } else if (std::hypot(check.accepted.x - pose.x, check.accepted.y - pose.y) < 1e-9) {
      check.reason = "原始偏好朝向存在足迹冲突，原地调整朝向后可放置整车";
    } else {
      check.reason = "原始足迹存在冲突，已在吸附范围内找到可放置整车的候选位姿";
    }
    checks.push_back(std::move(check));
  }
  return checks;
}
struct SegmentSearch {
  std::vector<PathPoint> path;
  bool reference = false;
  SearchDiagnostics hybrid, grid;
};
class WaypointPlanner {
 public:
  WaypointPlanner(const Costmap& map, Vehicle vehicle, PlannerOptions options)
      : map_(map), vehicle_(vehicle), options_(std::move(options)) {}

  PlanResult plan(const std::vector<PathPoint>& waypoints) const {
    PlanResult result;
    if (!hasMapStorage(map_)) {
      result.message = "代价地图数据不完整，无法规划";
      return result;
    }
    if (waypoints.size() < 2) {
      result.message = "至少需要起点和终点";
      return result;
    }
    if (options_.planner != "hybrid" && options_.planner != "grid") {
      result.message = "未知规划器：" + options_.planner;
      return result;
    }

    const VehicleTraversal strict(map_, false);
    const VehicleTraversal relaxed(map_, true);
    const bool explicit_allow = options_.low_obstacle_policy == LowObstaclePolicy::Allow;
    const bool may_relax = options_.low_obstacle_policy == LowObstaclePolicy::PreferAvoid;
    const auto strict_checks = buildWaypointChecks(map_, vehicle_, waypoints,
                                                    options_, strict, strict);
    const auto conditional_checks = may_relax
        ? buildWaypointChecks(map_, vehicle_, waypoints, options_, relaxed, strict)
        : std::vector<WaypointCheck>{};
    result.checks = explicit_allow
        ? buildWaypointChecks(map_, vehicle_, waypoints, options_, relaxed, strict)
        : strict_checks;
    if (explicit_allow) result.preference_message = "按显式配置允许低障通行";

    if (may_relax) {
      for (size_t i = 0; i < result.checks.size(); ++i) {
        if (!strict_checks[i].valid && conditional_checks[i].valid) {
          result.checks[i] = conditional_checks[i];
        }
      }
    }
    for (size_t i = 0; i < result.checks.size(); ++i) {
      if (result.checks[i].valid) continue;
      setWaypointFailure(result, i, waypoints.size());
      return result;
    }

    std::vector<PathPoint> selected_waypoints;
    selected_waypoints.reserve(result.checks.size());
    for (const auto& check : result.checks) selected_waypoints.push_back(check.accepted);
    result.waypoints = selected_waypoints;
    PathPoint current = selected_waypoints.front();
    bool used_reference = options_.planner == "grid";
    std::vector<PathPoint> full_path;
    double low_exposure = 0.0;
    bool touched_low = false;

    for (size_t segment = 0; segment + 1 < selected_waypoints.size(); ++segment) {
      const PathPoint target = selected_waypoints[segment + 1];
      const bool strict_start = strict_checks[segment].valid && strict.poseFree(vehicle_, current);
      const bool strict_goal = strict_checks[segment + 1].valid;
      bool use_relaxed = explicit_allow || (may_relax && (!strict_start || !strict_goal));
      SegmentSearch search;
      if (!use_relaxed) {
        search = planSegment(current, target, result.checks[segment + 1].explicit_yaw,
                             strict);
        if (search.path.empty() && may_relax && strictSearchExhausted(search)) {
          use_relaxed = true;
          result.preference_message = "严格路段搜索队列耗尽，才开始评估低障次优路线";
        }
      } else if (may_relax) {
        result.preference_message = "必需路径点或当前位姿只有在允许低障通行时有效";
      }

      if (use_relaxed) {
        result.low_obstacle_relaxed = true;
        search = planSegment(current, target, result.checks[segment + 1].explicit_yaw,
                             relaxed);
      }
      if (search.path.empty()) {
        result.failed_segment = static_cast<int>(segment);
        if (may_relax && !result.low_obstacle_relaxed &&
            !strictSearchExhausted(search)) {
          result.preference_message = "严格搜索达到预算或未完成，无法确认是否存在安全路线；未放行低障";
        }
        result.message = segmentFailure(segment, selected_waypoints.size() - 1,
                                        search, use_relaxed);
        return result;
      }

      const VehicleTraversal& traversal = use_relaxed ? relaxed : strict;
      for (auto& pose : search.path) pose = poseWithGround(map_, pose);
      if (options_.smooth) {
        const auto smoothed = smoothCurvaturePath(map_, vehicle_, search.path,
                                                   traversal, !search.reference);
        bool ignored_low = false;
        const double smoothed_exposure = pathLowExposure(
            map_, vehicle_, smoothed, traversal, !search.reference, ignored_low);
        if (std::isfinite(smoothed_exposure)) search.path = smoothed;
      }
      bool segment_touched_low = false;
      const double segment_exposure = pathLowExposure(
          map_, vehicle_, search.path, traversal, !search.reference,
          segment_touched_low);
      if (!std::isfinite(segment_exposure)) {
        result.failed_segment = static_cast<int>(segment);
        result.message = "最终路径复核未通过车辆足迹、净空或路径几何检查";
        return result;
      }
      low_exposure += segment_exposure;
      touched_low = touched_low || segment_touched_low;
      if (full_path.empty()) {
        full_path.insert(full_path.end(), search.path.begin(), search.path.end());
      } else {
        const size_t begin = std::hypot(full_path.back().x - search.path.front().x,
                                        full_path.back().y - search.path.front().y) < 1e-6
                                 ? 1 : 0;
        full_path.insert(full_path.end(), search.path.begin() + begin, search.path.end());
      }
      current = search.path.back();
      used_reference = used_reference || search.reference;
    }

    if (full_path.empty()) {
      result.message = "规划结果为空";
      return result;
    }
    for (auto& pose : full_path) pose = poseWithGround(map_, pose);
    result.low_obstacle_used = touched_low || low_exposure > 1e-9;
    result.success = true;
    result.fallback = used_reference;
    result.path = std::move(full_path);
    if (used_reference) {
      result.message = "已返回经过车辆足迹碰撞检查的栅格参考路径；该路径不保证满足最小转弯半径";
    } else {
      result.message = "Hybrid A* 曲率路径规划成功";
    }
    if (result.low_obstacle_used) result.message += "；路线按次优策略接触了低障";
    else if (result.low_obstacle_relaxed) result.message += "；已评估低障次优策略，但最终路径未接触低障";
    else if (may_relax) result.preference_message = "已找到无低障路线，未进入次优阶段";
    return result;
  }

 private:
  bool strictSearchExhausted(const SegmentSearch& search) const {
    return options_.planner == "grid"
        ? search.grid.completion == SearchCompletion::QueueExhausted
        : search.hybrid.completion == SearchCompletion::QueueExhausted &&
              search.grid.completion == SearchCompletion::QueueExhausted;
  }

  SegmentSearch planSegment(const PathPoint& start, const PathPoint& goal,
                            bool explicit_goal_yaw,
                            const VehicleTraversal& traversal) const {
    SegmentSearch result;
    if (options_.planner == "hybrid") {
      result.path = planHybrid(map_, vehicle_, start, goal, options_,
                               explicit_goal_yaw, traversal, &result.hybrid);
    }
    if (!result.path.empty()) return result;
    result.path = planGridAStarWithSnap(map_, start.x, start.y, goal.x, goal.y,
                                        options_.snap_distance, &vehicle_,
                                        options_.time_limit_s, &traversal,
                                        &result.grid);
    result.reference = true;
    if (!result.path.empty()) {
      result.path.front().yaw = start.yaw;
      if (explicit_goal_yaw) result.path.back().yaw = goal.yaw;
      if (!referencePathSafe(map_, vehicle_, result.path, traversal)) {
        result.grid.stop = "最终整车路径复核未通过";
        result.grid.completion = SearchCompletion::Invalid;
        result.path.clear();
      }
    }
    return result;
  }

  void setWaypointFailure(PlanResult& result, size_t i, size_t count) const {
    result.failed_waypoint = static_cast<int>(i);
    const std::string name = i == 0 ? "起点" :
        i + 1 == count ? "终点" : "中间点 " + std::to_string(i);
    result.message = name + "（第 " + std::to_string(i + 1) +
                     " 个路径点）预检失败：" + result.checks[i].reason;
  }

  std::string segmentFailure(size_t segment, size_t count,
                             const SegmentSearch& search,
                             bool relaxed) const {
    std::ostringstream stream;
    stream << "第 " << (segment + 1) << "/" << count << " 段规划失败：";
    if (options_.planner == "hybrid") stream << search.hybrid.describe("Hybrid") << "；";
    stream << search.grid.describe("整车栅格参考搜索")
           << "。端点预检通过不代表两点之间可达";
    if (relaxed) stream << "；低障策略下仍未找到可验证路线";
    return stream.str();
  }

  const Costmap& map_;
  Vehicle vehicle_;
  PlannerOptions options_;
};
}
std::vector<WaypointCheck> checkWaypoints(const Costmap& cm, const Vehicle& vehicle,
                                         const std::vector<PathPoint>& waypoints,
                                         const PlannerOptions& options) {
  const VehicleTraversal strict(cm, false);
  const VehicleTraversal allow(cm, true);
  const VehicleTraversal& selected = options.low_obstacle_policy == LowObstaclePolicy::Allow
                                          ? allow : strict;
  auto checks = buildWaypointChecks(cm, vehicle, waypoints, options, selected, strict);
  if (options.low_obstacle_policy != LowObstaclePolicy::PreferAvoid) return checks;
  const VehicleTraversal relaxed(cm, true);
  const auto conditional = buildWaypointChecks(cm, vehicle, waypoints, options,
                                                relaxed, strict);
  for (size_t i = 0; i < checks.size(); ++i) {
    if (!checks[i].valid && conditional[i].valid) checks[i] = conditional[i];
  }
  return checks;
}
PlanResult planWaypoints(const Costmap& cm, const Vehicle& vehicle,
                         const std::vector<PathPoint>& waypoints,
                         const PlannerOptions& options) {
  return WaypointPlanner(cm, vehicle, options).plan(waypoints);
}
}
