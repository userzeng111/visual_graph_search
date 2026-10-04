#include "pcdnav/algorithms/planning.hpp"
#include "detail/planning.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <cstdint>
#include <limits>
#include <queue>
#include <sstream>
#include <tuple>
#include <unordered_map>
#include <vector>
namespace pcdnav::algorithm_detail {
namespace {
constexpr double kPi = 3.14159265358979323846;
struct PoseKey {
  int row = 0;
  int col = 0;
  int heading = 0;

  bool operator==(const PoseKey& other) const {
    return row == other.row && col == other.col && heading == other.heading;
  }
};
struct PoseKeyHash {
  size_t operator()(const PoseKey& key) const {
    const size_t a = std::hash<int>{}(key.row);
    const size_t b = std::hash<int>{}(key.col);
    const size_t c = std::hash<int>{}(key.heading);
    return a ^ (b << 1) ^ (c << 7);
  }
};
PoseKey makePoseKey(const Costmap& cm, const PathPoint& pose, int heading_bins) {
  int row = 0;
  int col = 0;
  if (!worldToCellSafe(cm, pose.x, pose.y, row, col)) {
    return {std::numeric_limits<int>::min(), std::numeric_limits<int>::min(), 0};
  }
  const int bins = std::max(1, heading_bins);
  const double wrapped = normalizeYaw(pose.yaw) + kPi;
  // 整桶原语多次累加存在浮点误差；边界按同一侧归桶，首尾桶在 ±π 处相接。
  double bucket = wrapped / (2.0 * kPi) * bins;
  const double nearest = std::round(bucket);
  if (std::abs(bucket - nearest) <= 1e-9) bucket = nearest;
  const int heading = static_cast<int>(std::floor(bucket)) % bins;
  return {row, col, heading};
}
}
void SearchDiagnostics::reject(const PathPoint& pose) {
  if (blocked++ == 0) first_blocked = pose;
}
std::string SearchDiagnostics::describe(const char* name) const {
  std::ostringstream stream;
  stream << name << "：" << stop << "，扩展 " << expansions
         << "，足迹/净空或扫掠受阻 " << blocked;
  if (blocked > 0) {
    stream << "（首个受阻候选 " << first_blocked.x << ", "
           << first_blocked.y << "）";
  }
  return stream.str();
}
std::vector<PathPoint> smoothCurvaturePath(const Costmap& cm,
                                            const Vehicle& vehicle,
                                            const std::vector<PathPoint>& path,
                                            const VehicleTraversal& traversal,
                                            bool original_is_curve) {
  if (path.size() < 3) return path;
  std::vector<PathPoint> out;
  out.reserve(path.size());
  out.push_back(path.front());
  size_t index = 0;
  while (index + 1 < path.size()) {
    size_t selected = index + 1;
    const size_t last = std::min(path.size() - 1, index + 8);
    for (size_t candidate = last; candidate > index + 1; --candidate) {
      double signed_length = 0.0;
      double curvature = 0.0;
      bool original_touched_low = false;
      const double original_exposure = pathLowExposure(
          cm, vehicle, path, traversal, original_is_curve, original_touched_low,
          index, candidate);
      double shortcut_exposure = 0.0;
      bool shortcut_safe = false;
      if (makeConstantCurve(out.back(), path[candidate], vehicle, signed_length,
                            curvature)) {
        if (original_is_curve) {
          shortcut_safe = sweepCurveFree(cm, vehicle, out.back(), signed_length,
                                         curvature, traversal, &shortcut_exposure);
        } else {
          shortcut_safe = sweepCurveFree(cm, vehicle, out.back(), signed_length,
                                         curvature, traversal) &&
              sweepLineFree(cm, vehicle, out.back(), path[candidate], traversal,
                            &shortcut_exposure);
        }
      }
      if (std::isfinite(original_exposure) && shortcut_safe &&
          (!traversal.allowLow() || shortcut_exposure <= original_exposure + 1e-9)) {
        selected = candidate;
        break;
      }
    }
    out.push_back(path[selected]);
    index = selected;
  }
  for (auto& pose : out) pose = poseWithGround(cm, pose);
  return out;
}
struct HybridNode {
  PathPoint pose;
  double g = 0.0;
  int parent = -1;
};
struct HeapNode {
  double f = 0.0;
  double g = 0.0;
  int node = -1;

  bool operator>(const HeapNode& other) const { return f > other.f; }
};
std::vector<PathPoint> planHybrid(const Costmap& cm, const Vehicle& vehicle,
                                  PathPoint start, const PathPoint& goal,
                                  const PlannerOptions& options,
                                  bool require_goal_yaw,
                                  const VehicleTraversal& traversal,
                                  SearchDiagnostics* diagnostic) {
  SearchDiagnostics local_diagnostic;
  if (!diagnostic) diagnostic = &local_diagnostic;
  start = poseWithGround(cm, start);
  if (!std::isfinite(start.z) || !traversal.poseFree(vehicle, start)) {
    diagnostic->completion = SearchCompletion::Invalid;
    diagnostic->stop = "起点不满足当前通行策略";
    return {};
  }
  const int heading_bins = std::max(1, options.heading_bins);
  const double heading_tolerance = 2.0 * kPi / heading_bins;
  const auto reachedGoal = [&](const PathPoint& pose) {
    return std::hypot(goal.x - pose.x, goal.y - pose.y) <= options.goal_tolerance &&
           (!require_goal_yaw ||
            std::abs(yawDifference(pose.yaw, goal.yaw)) <= heading_tolerance);
  };
  if (reachedGoal(start)) {
    return {start};
  }

  if (heading_bins < 3 || !std::isfinite(options.step_size) ||
      !std::isfinite(vehicle.min_turn_radius) || vehicle.min_turn_radius <= 0.0) {
    diagnostic->stop = "运动原语参数无效（朝向桶至少为 3，步长和转弯半径须有限且半径为正）";
    diagnostic->completion = SearchCompletion::Invalid;
    return {};
  }
  // 弦长须离开当前格，转角须跨越整数个朝向桶；否则合法转向会被同桶直行剪掉。
  const double min_chord = std::max(options.step_size,
                                    std::sqrt(2.0) * cm.resolution * (1.0 + 1e-6));
  const double bin_angle = 2.0 * kPi / heading_bins;
  const double requested_angle = 2.0 * std::asin(
      std::min(1.0, min_chord / (2.0 * vehicle.min_turn_radius)));
  const int turn_bins = std::max(1, std::min(heading_bins / 2,
      static_cast<int>(std::ceil(requested_angle / bin_angle))));
  const double turn_angle = turn_bins * bin_angle;
  // 粗格配极小半径时扩大实际圆弧半径，仍满足最小半径，且不生成整圈原语。
  const double radius = std::max(vehicle.min_turn_radius,
      min_chord / (2.0 * std::sin(turn_angle * 0.5)));
  const double turn_step = radius * turn_angle;
  // 直行只需离格，不随极大转弯半径变长，以保留短距离目标的采样密度。
  const double straight_step = min_chord;
  if (!std::isfinite(turn_step) || !std::isfinite(straight_step)) {
    diagnostic->stop = "运动原语长度超出有限数值范围";
    diagnostic->completion = SearchCompletion::Invalid;
    return {};
  }
  const auto started = std::chrono::steady_clock::now();

  std::vector<HybridNode> nodes;
  nodes.push_back({start, 0.0, -1});
  std::unordered_map<PoseKey, double, PoseKeyHash> best_g;
  best_g[makePoseKey(cm, start, heading_bins)] = 0.0;
  std::priority_queue<HeapNode, std::vector<HeapNode>, std::greater<HeapNode>> open;
  open.push({std::hypot(goal.x - start.x, goal.y - start.y), 0.0, 0});

  const std::array<int, 3> steers = {-1, 0, 1};
  while (!open.empty()) {
    if (diagnostic->expansions >= std::max(0, options.max_expansions)) {
      diagnostic->stop = "达到扩展预算";
      diagnostic->completion = SearchCompletion::BudgetLimit;
      break;
    }
    if (options.time_limit_s > 0.0 &&
        std::chrono::duration<double>(std::chrono::steady_clock::now() - started)
                .count() > options.time_limit_s) {
      diagnostic->stop = "达到时间上限";
      diagnostic->completion = SearchCompletion::BudgetLimit;
      break;
    }

    const HeapNode queued = open.top();
    open.pop();
    // 后续会向 nodes 追加元素，必须复制当前节点以避免扩容后引用失效。
    const HybridNode current = nodes[queued.node];
    const PoseKey current_key = makePoseKey(cm, current.pose, heading_bins);
    const auto best = best_g.find(current_key);
    if (best == best_g.end() || queued.g > best->second + 1e-9) continue;

    if (reachedGoal(current.pose)) {
      std::vector<PathPoint> path;
      for (int index = queued.node; index >= 0; index = nodes[index].parent) {
        path.push_back(poseWithGround(cm, nodes[index].pose));
      }
      std::reverse(path.begin(), path.end());
      return path;
    }

    ++diagnostic->expansions;
    for (const double direction : {1.0, -1.0}) {
      if (direction < 0.0 && !options.allow_reverse) continue;
      for (const int steer : steers) {
        const double step = steer == 0 ? straight_step : turn_step;
        const double curvature = static_cast<double>(steer) / radius;
        const double signed_length = direction * step;
        PathPoint next = advanceCurve(current.pose, signed_length, curvature);
        next = poseWithGround(cm, next);
        double low_exposure = 0.0;
        if (!std::isfinite(next.z) ||
            !sweepCurveFree(cm, vehicle, current.pose, signed_length, curvature,
                            traversal, &low_exposure)) {
          diagnostic->reject(next);
          continue;
        }

        const double turn_penalty = steer == 0 ? 0.0 : 0.03 * step;
        const double reverse_penalty = direction < 0.0 ? 0.5 * step : 0.0;
        const double next_g = current.g + step + turn_penalty + reverse_penalty +
                              (traversal.allowLow() ? 5.0 * low_exposure : 0.0);
        const PoseKey next_key = makePoseKey(cm, next, heading_bins);
        const auto old = best_g.find(next_key);
        if (old != best_g.end() && next_g >= old->second - 1e-9) continue;
        best_g[next_key] = next_g;
        nodes.push_back({next, next_g, queued.node});
        const double heuristic = std::hypot(goal.x - next.x, goal.y - next.y);
        open.push({next_g + heuristic, next_g,
                   static_cast<int>(nodes.size() - 1)});
      }
    }
  }
  return {};
}
std::vector<PathPoint> planGridAStarWithSnap(const Costmap& cm, double sx,
                                                    double sy, double gx, double gy,
                                                    double max_snap_distance,
                                                    const Vehicle* vehicle,
                                                    double time_limit_s,
                                                    const VehicleTraversal* traversal,
                                                    SearchDiagnostics* diagnostic) {
  SearchDiagnostics local_diagnostic;
  if (!diagnostic) diagnostic = &local_diagnostic;
  if (!hasMapStorage(cm) || !std::isfinite(sx) || !std::isfinite(sy) ||
      !std::isfinite(gx) || !std::isfinite(gy) ||
      !std::isfinite(max_snap_distance) || max_snap_distance < 0.0) {
    diagnostic->completion = SearchCompletion::Invalid;
    diagnostic->stop = "栅格搜索参数无效";
    return {};
  }

  int start_row = 0;
  int start_col = 0;
  int goal_row = 0;
  int goal_col = 0;
  if (vehicle) {
    // 正式车辆接口已经完成端点预检；保留其精确位置，不再吸附到中心格参考路径。
    if (!worldToCellSafe(cm, sx, sy, start_row, start_col) ||
        !worldToCellSafe(cm, gx, gy, goal_row, goal_col) ||
        !cm.inBounds(start_row, start_col) || !cm.inBounds(goal_row, goal_col)) {
      diagnostic->stop = "已预检端点超出地图范围";
      diagnostic->completion = SearchCompletion::Invalid;
      return {};
    }
  } else {
    if (!findNearestGridCell(cm, sx, sy, max_snap_distance, start_row, start_col) ||
        !findNearestGridCell(cm, gx, gy, max_snap_distance, goal_row, goal_col)) {
      return {};
    }
  }

  const int count = cm.rows * cm.cols;
  const float infinity = std::numeric_limits<float>::infinity();
  std::vector<float> g_cost(count, infinity);
  std::vector<int> parent(count, -1);
  std::vector<uint8_t> closed(count, 0);
  using QueueNode = std::tuple<float, float, int, int>;
  std::priority_queue<QueueNode, std::vector<QueueNode>, std::greater<QueueNode>> open;
  const auto index = [&cm](int row, int col) { return cm.index(row, col); };
  const auto heuristic = [goal_row, goal_col](int row, int col) {
    return static_cast<float>(std::hypot(row - goal_row, col - goal_col));
  };
  const auto position = [&](int row, int col) {
    PathPoint pose;
    cm.cellToWorld(row, col, pose.x, pose.y);
    if (vehicle && row == start_row && col == start_col) {
      pose.x = sx;
      pose.y = sy;
    } else if (vehicle && row == goal_row && col == goal_col) {
      pose.x = gx;
      pose.y = gy;
    }
    return poseWithGround(cm, pose);
  };
  const VehicleTraversal strict_traversal(cm, false);
  const VehicleTraversal& rules = traversal ? *traversal : strict_traversal;
  const auto cellFree = [&](int row, int col) {
    if (!vehicle) return gridCellFree(cm, row, col);
    return rules.gridCellFree(row, col, vehicle);
  };

  if (vehicle && (!cellFree(start_row, start_col) || !cellFree(goal_row, goal_col))) {
    diagnostic->stop = "端点中心格不满足栅格阻挡规则";
    diagnostic->reject(!cellFree(start_row, start_col) ? position(start_row, start_col)
                                                      : position(goal_row, goal_col));
    return {};
  }

  if (vehicle && start_row == goal_row && start_col == goal_col) {
    PathPoint from = poseWithGround(cm, {sx, sy, std::atan2(gy - sy, gx - sx), 0.0});
    PathPoint to = poseWithGround(cm, {gx, gy, from.yaw, 0.0});
    if (sweepLineFree(cm, *vehicle, from, to, rules)) return {from, to};
    diagnostic->reject(to);
    diagnostic->stop = "同格端点之间的整车扫掠受阻";
    return {};
  }

  const int start_index = index(start_row, start_col);
  g_cost[start_index] = 0.0F;
  open.emplace(heuristic(start_row, start_col), 0.0F, start_row, start_col);
  const std::array<int, 8> dr = {-1, -1, -1, 0, 0, 1, 1, 1};
  const std::array<int, 8> dc = {-1, 0, 1, -1, 1, -1, 0, 1};
  const auto started = std::chrono::steady_clock::now();

  while (!open.empty()) {
    if (time_limit_s > 0.0 &&
        std::chrono::duration<double>(std::chrono::steady_clock::now() - started)
                .count() > time_limit_s) {
      diagnostic->stop = "达到时间上限";
      diagnostic->completion = SearchCompletion::BudgetLimit;
      break;
    }
    const auto [f_score, current_g, row, col] = open.top();
    (void)f_score;
    open.pop();
    const int current_index = index(row, col);
    if (closed[current_index] != 0 || current_g > g_cost[current_index] + 1e-6F) {
      continue;
    }
    closed[current_index] = 1;
    if (row == goal_row && col == goal_col) {
      std::vector<std::pair<int, int>> cells;
      for (int cursor = current_index; cursor >= 0; cursor = parent[cursor]) {
        cells.emplace_back(cursor / cm.cols, cursor % cm.cols);
      }
      std::reverse(cells.begin(), cells.end());
      std::vector<PathPoint> path;
      path.reserve(cells.size());
      for (size_t i = 0; i < cells.size(); ++i) {
        PathPoint pose = position(cells[i].first, cells[i].second);
        double yaw = 0.0;
        if (i + 1 < cells.size()) {
          const PathPoint next = position(cells[i + 1].first, cells[i + 1].second);
          yaw = std::atan2(next.y - pose.y, next.x - pose.x);
        } else if (i > 0) {
          yaw = path.back().yaw;
        } else {
          yaw = std::atan2(gy - sy, gx - sx);
        }
        pose.yaw = normalizeYaw(yaw);
        path.push_back(pose);
      }
      return path;
    }

    ++diagnostic->expansions;
    for (size_t neighbor = 0; neighbor < dr.size(); ++neighbor) {
      const int next_row = row + dr[neighbor];
      const int next_col = col + dc[neighbor];
      if (!cellFree(next_row, next_col)) {
        if (vehicle) diagnostic->reject(position(next_row, next_col));
        continue;
      }
      if (dr[neighbor] != 0 && dc[neighbor] != 0 &&
          (!cellFree(row + dr[neighbor], col) ||
           !cellFree(row, col + dc[neighbor]))) {
        if (vehicle) diagnostic->reject(position(next_row, next_col));
        continue;
      }
      const int next_index = index(next_row, next_col);
      if (closed[next_index] != 0) continue;
      const float distance = dr[neighbor] != 0 && dc[neighbor] != 0 ? 1.41421356F : 1.0F;
      const double extra_cost =
          cm.cost.size() == static_cast<size_t>(count) &&
                  std::isfinite(cm.cost[next_index])
              ? std::max(0.0, std::min(100.0, cm.cost[next_index])) / 100.0
              : 0.0;
      double low_exposure = 0.0;
      if (vehicle && !sweepLineFree(cm, *vehicle, position(row, col),
                                     position(next_row, next_col), rules,
                                     &low_exposure)) {
        diagnostic->reject(position(next_row, next_col));
        continue;
      }
      const float next_g = current_g + distance * static_cast<float>(1.0 + extra_cost) +
                           static_cast<float>(rules.allowLow() ? 5.0 * low_exposure : 0.0);
      if (next_g >= g_cost[next_index] - 1e-6F) continue;
      g_cost[next_index] = next_g;
      parent[next_index] = current_index;
      open.emplace(next_g + heuristic(next_row, next_col), next_g, next_row,
                   next_col);
    }
  }
  return {};
}
bool autoGoalsWithTraversal(const Costmap& cm, const Vehicle& vehicle,
                                   PathPoint& start, PathPoint& goal,
                                   const VehicleTraversal& traversal) {
  if (!hasMapStorage(cm)) return false;
  const int count = cm.rows * cm.cols;
  // 自动演示端点须能容纳任意朝向的车辆。用含安全余量矩形的外接圆包围正方形筛选，
  // 不修改代价地图，也不启用膨胀；只会让自动选点避开墙边和窄通道。
  if (!std::isfinite(vehicle.length) || !std::isfinite(vehicle.width) ||
      !std::isfinite(vehicle.height) || !std::isfinite(vehicle.headroom) ||
      !std::isfinite(vehicle.safety_margin) || vehicle.length <= 0.0 ||
      vehicle.width <= 0.0 || vehicle.height <= 0.0 || vehicle.headroom < 0.0 ||
      vehicle.safety_margin < 0.0) {
    return false;
  }
  Vehicle safe_vehicle = vehicle;
  const double radius = std::hypot(vehicle.length * 0.5 + vehicle.safety_margin,
                                   vehicle.width * 0.5 + vehicle.safety_margin);
  safe_vehicle.length = 2.0 * radius;
  safe_vehicle.width = 2.0 * radius;
  safe_vehicle.safety_margin = 0.0;
  if (!std::isfinite(radius) || radius <= 0.0) return false;
  std::vector<uint8_t> vehicle_free(count, 0);
  for (int row = 0; row < cm.rows; ++row) {
    for (int col = 0; col < cm.cols; ++col) {
      const int cell = cm.index(row, col);
      if (!traversal.gridCellFree(row, col, &safe_vehicle)) continue;
      double x = 0.0;
      double y = 0.0;
      cm.cellToWorld(row, col, x, y);
      vehicle_free[cell] = traversal.poseFree(safe_vehicle, {x, y, 0.0, 0.0}) ? 1 : 0;
    }
  }
  const auto cellFree = [&cm, &vehicle_free](int row, int col) {
    return cm.inBounds(row, col) && vehicle_free[cm.index(row, col)] != 0;
  };
  std::vector<uint8_t> visited(count, 0);
  std::vector<int> largest;
  const std::array<int, 8> dr = {-1, -1, -1, 0, 0, 1, 1, 1};
  const std::array<int, 8> dc = {-1, 0, 1, -1, 1, -1, 0, 1};

  for (int row = 0; row < cm.rows; ++row) {
    for (int col = 0; col < cm.cols; ++col) {
      const int first = cm.index(row, col);
      if (visited[first] != 0 || !cellFree(row, col)) continue;
      std::vector<int> component;
      std::queue<int> queue;
      queue.push(first);
      visited[first] = 1;
      while (!queue.empty()) {
        const int current = queue.front();
        queue.pop();
        component.push_back(current);
        const int cr = current / cm.cols;
        const int cc = current % cm.cols;
        for (size_t direction = 0; direction < dr.size(); ++direction) {
          const int nr = cr + dr[direction];
          const int nc = cc + dc[direction];
          if (!cellFree(nr, nc)) continue;
          if (dr[direction] != 0 && dc[direction] != 0 &&
              (!cellFree(cr + dr[direction], cc) ||
               !cellFree(cr, cc + dc[direction]))) {
            continue;
          }
          const int next = cm.index(nr, nc);
          if (visited[next] != 0) continue;
          visited[next] = 1;
          queue.push(next);
        }
      }
      if (component.size() > largest.size()) largest.swap(component);
    }
  }
  if (largest.size() < 2) return false;

  std::vector<uint8_t> member(count, 0);
  for (const int index : largest) member[index] = 1;
  // 自动演示优先选择同一车辆安全连通域中的最长水平或垂直直线段。
  // 它让默认 Hybrid A* 只需直行，避免用全图远端点制造无曲率解的演示失败。
  int first = -1;
  int second = -1;
  double longest_m = 0.0;
  const std::array<std::pair<int, int>, 2> directions = {{{0, 1}, {1, 0}}};
  const auto isMember = [&cm, &member](int row, int col) {
    return cm.inBounds(row, col) && member[cm.index(row, col)] != 0;
  };
  for (int row = 0; row < cm.rows; ++row) {
    for (int col = 0; col < cm.cols; ++col) {
      if (!isMember(row, col)) continue;
      for (const auto& [drow, dcol] : directions) {
        if (isMember(row - drow, col - dcol)) continue;
        int tail_row = row;
        int tail_col = col;
        int cells = 1;
        while (isMember(tail_row + drow, tail_col + dcol)) {
          tail_row += drow;
          tail_col += dcol;
          ++cells;
        }
        const double length_m = (cells - 1) * cm.resolution;
        if (cells >= 2 && length_m > longest_m) {
          longest_m = length_m;
          first = cm.index(row, col);
          second = cm.index(tail_row, tail_col);
        }
      }
    }
  }
  if (first < 0 || second < 0) return false;
  double sx = 0.0;
  double sy = 0.0;
  double gx = 0.0;
  double gy = 0.0;
  cm.cellToWorld(first / cm.cols, first % cm.cols, sx, sy);
  cm.cellToWorld(second / cm.cols, second % cm.cols, gx, gy);
  const double yaw = normalizeYaw(std::atan2(gy - sy, gx - sx));
  const PathPoint checked_start = poseWithGround(cm, {sx, sy, yaw, 0.0});
  const PathPoint checked_goal = poseWithGround(cm, {gx, gy, yaw, 0.0});
  if (!std::isfinite(checked_start.z) || !std::isfinite(checked_goal.z) ||
      !traversal.poseFree(vehicle, checked_start) ||
      !traversal.poseFree(vehicle, checked_goal)) {
    return false;
  }
  // 保留 NaN 语义，调用方可在有中间点时按相邻路径点推导航向。
  start = poseWithGround(cm, {sx, sy, missingHeight, 0.0});
  goal = poseWithGround(cm, {gx, gy, missingHeight, 0.0});
  return true;
}
}
namespace pcdnav {
using namespace algorithm_detail;
std::vector<PathPoint> planGridAStar(const Costmap& cm, double sx, double sy,
                                     double gx, double gy) {
  // 独立栅格接口保持固定 2m 上限；正式路径接口按 PlannerOptions::snap_distance。
  return planGridAStarWithSnap(cm, sx, sy, gx, gy, 2.0);
}
bool autoGoals(const Costmap& cm, const Vehicle& vehicle, PathPoint& start,
               PathPoint& goal) {
  const VehicleTraversal strict(cm, false);
  if (autoGoalsWithTraversal(cm, vehicle, start, goal, strict)) return true;
  return autoGoalsWithTraversal(cm, vehicle, start, goal, VehicleTraversal(cm, true));
}
}
