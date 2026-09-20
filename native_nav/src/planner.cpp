#include "pcdnav/core.hpp"

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <queue>
#include <sstream>
#include <tuple>
#include <unordered_map>

namespace pcdnav {
namespace {

constexpr double kPi = 3.14159265358979323846;

double normalizeYaw(double yaw) {
  if (!std::isfinite(yaw)) return missingHeight;
  const double wrapped = std::remainder(yaw, 2.0 * kPi);
  return wrapped <= -kPi ? kPi : wrapped;
}

double yawDifference(double to, double from) {
  return normalizeYaw(to - from);
}

bool hasMapStorage(const Costmap& cm) {
  const size_t count = static_cast<size_t>(std::max(0, cm.rows)) *
                       static_cast<size_t>(std::max(0, cm.cols));
  return cm.rows > 0 && cm.cols > 0 && std::isfinite(cm.origin_x) &&
         std::isfinite(cm.origin_y) && std::isfinite(cm.resolution) &&
         cm.resolution > 0.0 &&
         cm.region.size() == count && cm.lethal.size() == count &&
         cm.inflated.size() == count && cm.ground_z.size() == count &&
         cm.ceiling_z.size() == count;
}

bool worldToCellSafe(const Costmap& cm, double x, double y, int& row, int& col) {
  if (!hasMapStorage(cm) || !std::isfinite(x) || !std::isfinite(y)) return false;
  const long double grid_col =
      (static_cast<long double>(x) - static_cast<long double>(cm.origin_x)) /
      static_cast<long double>(cm.resolution);
  const long double grid_row =
      (static_cast<long double>(y) - static_cast<long double>(cm.origin_y)) /
      static_cast<long double>(cm.resolution);
  const long double min_int = static_cast<long double>(std::numeric_limits<int>::min());
  const long double max_int = static_cast<long double>(std::numeric_limits<int>::max());
  if (!std::isfinite(grid_col) || !std::isfinite(grid_row) ||
      grid_col < min_int || grid_col > max_int || grid_row < min_int ||
      grid_row > max_int) {
    return false;
  }
  col = static_cast<int>(std::floor(grid_col));
  row = static_cast<int>(std::floor(grid_row));
  return true;
}

bool groundAtSafe(const Costmap& cm, double x, double y, double& ground) {
  int row = 0;
  int col = 0;
  if (!worldToCellSafe(cm, x, y, row, col) || !cm.inBounds(row, col)) return false;
  ground = cm.ground_z[cm.index(row, col)];
  return std::isfinite(ground);
}

bool rawCellFree(const Costmap& cm, int row, int col, double vehicle_top) {
  if (!hasMapStorage(cm) || !cm.inBounds(row, col)) return false;
  const int index = cm.index(row, col);
  const uint8_t region = cm.region[index];
  // 未知、致命、低障和不可通行地形均不可作为车辆足迹的一部分。
  if (region == 1 || region == 2 || region == 5 || region == 6 ||
      cm.lethal[index] != 0 || !std::isfinite(cm.ground_z[index])) {
    return false;
  }
  const double ceiling = cm.ceiling_z[index];
  // NaN 是未知，正无穷是已确认的开阔净空；有限值是最低顶面。
  if (std::isnan(ceiling) ||
      (std::isfinite(ceiling) && ceiling < vehicle_top - 1e-9)) {
    return false;
  }
  return true;
}

bool gridCellFree(const Costmap& cm, int row, int col) {
  if (!hasMapStorage(cm) || !cm.inBounds(row, col)) return false;
  const int index = cm.index(row, col);
  const uint8_t region = cm.region[index];
  return region != 1 && region != 2 && region != 5 && region != 6 &&
         cm.lethal[index] == 0 && cm.inflated[index] == 0 &&
         std::isfinite(cm.ground_z[index]);
}

PathPoint poseWithGround(const Costmap& cm, PathPoint pose) {
  if (!groundAtSafe(cm, pose.x, pose.y, pose.z)) pose.z = missingHeight;
  return pose;
}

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

PathPoint advanceCurve(const PathPoint& pose, double signed_length,
                       double curvature) {
  PathPoint next = pose;
  if (std::abs(curvature) < 1e-10) {
    next.x += signed_length * std::cos(pose.yaw);
    next.y += signed_length * std::sin(pose.yaw);
    return next;
  }
  const double delta = signed_length * curvature;
  next.yaw = normalizeYaw(pose.yaw + delta);
  next.x += (std::sin(next.yaw) - std::sin(pose.yaw)) / curvature;
  next.y -= (std::cos(next.yaw) - std::cos(pose.yaw)) / curvature;
  return next;
}

bool sweepCurveFree(const Costmap& cm, const Vehicle& vehicle,
                    const PathPoint& pose, double signed_length,
                    double curvature) {
  const double spacing = std::max(0.05, cm.resolution * 0.5);
  const int samples = std::max(1, static_cast<int>(std::ceil(
      std::abs(signed_length) / spacing)));
  for (int i = 1; i <= samples; ++i) {
    PathPoint sample = advanceCurve(
        pose, signed_length * static_cast<double>(i) / samples, curvature);
    sample = poseWithGround(cm, sample);
    if (!std::isfinite(sample.z) || !isPoseFree(cm, vehicle, sample)) return false;
  }
  return true;
}

bool sweepLineFree(const Costmap& cm, const Vehicle& vehicle,
                   const PathPoint& from, const PathPoint& to) {
  const double dx = to.x - from.x;
  const double dy = to.y - from.y;
  const double distance = std::hypot(dx, dy);
  if (distance < 1e-9) return isPoseFree(cm, vehicle, poseWithGround(cm, from));
  const double yaw = std::atan2(dy, dx);
  const int samples = std::max(
      1, static_cast<int>(std::ceil(distance / std::max(0.05, cm.resolution * 0.5))));
  for (int i = 0; i <= samples; ++i) {
    const double t = static_cast<double>(i) / samples;
    PathPoint sample{from.x + dx * t, from.y + dy * t, yaw, 0.0};
    sample = poseWithGround(cm, sample);
    if (!std::isfinite(sample.z) || !isPoseFree(cm, vehicle, sample)) return false;
  }
  return true;
}

bool makeConstantCurve(const PathPoint& from, const PathPoint& to,
                       const Vehicle& vehicle, double& signed_length,
                       double& curvature) {
  const double dx = to.x - from.x;
  const double dy = to.y - from.y;
  const double chord = std::hypot(dx, dy);
  if (chord < 1e-8) return false;

  const double delta = yawDifference(to.yaw, from.yaw);
  if (std::abs(delta) < 1e-5) {
    const double dot = dx * std::cos(from.yaw) + dy * std::sin(from.yaw);
    signed_length = dot >= 0.0 ? chord : -chord;
    curvature = 0.0;
    return std::abs(yawDifference(to.yaw, from.yaw)) < 1e-4;
  }

  const double sin_half = std::sin(delta * 0.5);
  if (std::abs(sin_half) < 1e-8) return false;
  const double arc_length = chord * std::abs(delta) / (2.0 * std::abs(sin_half));
  const double middle_heading = from.yaw + delta * 0.5;
  const double direction_dot = dx * std::cos(middle_heading) +
                               dy * std::sin(middle_heading);
  signed_length = direction_dot >= 0.0 ? arc_length : -arc_length;
  curvature = delta / signed_length;
  if (std::abs(curvature) > 1.0 / std::max(vehicle.min_turn_radius, 1e-6) +
                               1e-6) {
    return false;
  }

  const PathPoint predicted = advanceCurve(from, signed_length, curvature);
  return std::hypot(predicted.x - to.x, predicted.y - to.y) < 1e-4 &&
         std::abs(yawDifference(predicted.yaw, to.yaw)) < 1e-4;
}

std::vector<PathPoint> smoothCurvaturePath(const Costmap& cm,
                                            const Vehicle& vehicle,
                                            const std::vector<PathPoint>& path) {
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
      if (makeConstantCurve(out.back(), path[candidate], vehicle, signed_length,
                            curvature) &&
          sweepCurveFree(cm, vehicle, out.back(), signed_length, curvature)) {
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

struct SearchDiagnostics {
  std::string stop = "搜索队列耗尽";
  int expansions = 0, blocked = 0;
  PathPoint first_blocked;

  void reject(const PathPoint& pose) {
    if (blocked++ == 0) first_blocked = pose;
  }

  std::string describe(const char* name) const {
    std::ostringstream stream;
    stream << name << "：" << stop << "，扩展 " << expansions
           << "，足迹/净空或扫掠受阻 " << blocked;
    if (blocked > 0) {
      stream << "（首个受阻候选 " << first_blocked.x << ", "
             << first_blocked.y << "）";
    }
    return stream.str();
  }
};

std::vector<PathPoint> planHybrid(const Costmap& cm, const Vehicle& vehicle,
                                  PathPoint start, const PathPoint& goal,
                                  const PlannerOptions& options,
                                  bool require_goal_yaw,
                                  SearchDiagnostics* diagnostic = nullptr) {
  SearchDiagnostics local_diagnostic;
  if (!diagnostic) diagnostic = &local_diagnostic;
  start = poseWithGround(cm, start);
  if (!std::isfinite(start.z) || !isPoseFree(cm, vehicle, start)) return {};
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
      break;
    }
    if (options.time_limit_s > 0.0 &&
        std::chrono::duration<double>(std::chrono::steady_clock::now() - started)
                .count() > options.time_limit_s) {
      diagnostic->stop = "达到时间上限";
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
        if (!std::isfinite(next.z) ||
            !sweepCurveFree(cm, vehicle, current.pose, signed_length, curvature)) {
          diagnostic->reject(next);
          continue;
        }

        const double turn_penalty = steer == 0 ? 0.0 : 0.03 * step;
        const double reverse_penalty = direction < 0.0 ? 0.5 * step : 0.0;
        const double next_g = current.g + step + turn_penalty + reverse_penalty;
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

bool findNearestGridCell(const Costmap& cm, double x, double y, double max_distance,
                         int& out_row, int& out_col) {
  int row = 0;
  int col = 0;
  if (!worldToCellSafe(cm, x, y, row, col) || !std::isfinite(max_distance) ||
      max_distance < 0.0) {
    return false;
  }
  const int max_radius = std::max(
      0, static_cast<int>(std::ceil(max_distance / std::max(cm.resolution, 1e-6))));
  double best_distance = std::numeric_limits<double>::infinity();
  bool found = false;
  for (int radius = 0; radius <= max_radius; ++radius) {
    for (int dr = -radius; dr <= radius; ++dr) {
      for (int dc = -radius; dc <= radius; ++dc) {
        if (std::max(std::abs(dr), std::abs(dc)) != radius) continue;
        const int rr = row + dr;
        const int cc = col + dc;
        if (!gridCellFree(cm, rr, cc)) continue;
        double wx = 0.0;
        double wy = 0.0;
        cm.cellToWorld(rr, cc, wx, wy);
        const double distance = std::hypot(wx - x, wy - y);
        if (distance <= max_distance + 1e-9 && distance < best_distance) {
          best_distance = distance;
          out_row = rr;
          out_col = cc;
          found = true;
        }
      }
    }
    if (found) return true;
  }
  return false;
}

bool snapPose(const Costmap& cm, const Vehicle& vehicle, const PathPoint& requested,
              const PlannerOptions& options, bool explicit_yaw, PathPoint& snapped) {
  const double max_distance = options.snap_distance;
  if (!std::isfinite(requested.x) || !std::isfinite(requested.y) ||
      !std::isfinite(requested.yaw) || !std::isfinite(max_distance) ||
      max_distance < 0.0 || !hasMapStorage(cm)) {
    return false;
  }
  // 先保持原位置，自动航向按与偏好朝向的夹角从近到远检查；显式航向绝不改写。
  const int headings = explicit_yaw ? 1 : std::max(1, options.heading_bins);
  const auto tryPosition = [&](double x, double y) {
    PathPoint candidate = poseWithGround(cm, {x, y, requested.yaw, 0.0});
    if (!std::isfinite(candidate.z)) return false;
    for (int heading = 0; heading < headings; ++heading) {
      const int offset = (heading + 1) / 2 * (heading % 2 == 1 ? 1 : -1);
      candidate.yaw = normalizeYaw(requested.yaw + offset * 2.0 * kPi / headings);
      if (isPoseFree(cm, vehicle, candidate)) {
        snapped = candidate;
        return true;
      }
    }
    return false;
  };
  if (tryPosition(requested.x, requested.y)) return true;

  // 只枚举吸附圆内的栅格中心，按真实欧氏距离排序，避免方形环过早返回较远点。
  const auto lower = [](long double value, int count) {
    return static_cast<int>(std::max(0.0L, std::min(static_cast<long double>(count),
                                                 std::floor(value))));
  };
  const auto upper = [](long double value, int count) {
    return static_cast<int>(std::max(-1.0L, std::min(static_cast<long double>(count - 1),
                                                  std::ceil(value))));
  };
  const int first_row = lower((static_cast<long double>(requested.y) - max_distance - cm.origin_y) / cm.resolution, cm.rows);
  const int last_row = upper((static_cast<long double>(requested.y) + max_distance - cm.origin_y) / cm.resolution, cm.rows);
  const int first_col = lower((static_cast<long double>(requested.x) - max_distance - cm.origin_x) / cm.resolution, cm.cols);
  const int last_col = upper((static_cast<long double>(requested.x) + max_distance - cm.origin_x) / cm.resolution, cm.cols);
  std::vector<std::tuple<double, double, double>> candidates;
  for (int row = first_row; row <= last_row; ++row) {
    for (int col = first_col; col <= last_col; ++col) {
      double x = 0.0, y = 0.0;
      cm.cellToWorld(row, col, x, y);
      const double distance = std::hypot(x - requested.x, y - requested.y);
      if (distance <= max_distance + 1e-9) candidates.emplace_back(distance, x, y);
    }
  }
  std::sort(candidates.begin(), candidates.end());
  for (const auto& [distance, x, y] : candidates) {
    (void)distance;
    if (tryPosition(x, y)) return true;
  }
  return false;
}

bool referencePathSafe(const Costmap& cm, const Vehicle& vehicle,
                       const std::vector<PathPoint>& path) {
  if (path.empty()) return false;
  for (const auto& pose : path) {
    const PathPoint projected = poseWithGround(cm, pose);
    if (!std::isfinite(projected.z) || !isPoseFree(cm, vehicle, projected)) {
      return false;
    }
  }
  for (size_t i = 1; i < path.size(); ++i) {
    if (!sweepLineFree(cm, vehicle, path[i - 1], path[i])) return false;
  }
  return true;
}

}  // namespace

static bool checkPoseFree(const Costmap& cm, const Vehicle& vehicle,
                          const PathPoint& pose,
                          std::vector<std::array<int, 2>>* blocked = nullptr) {
  if (!std::isfinite(pose.x) || !std::isfinite(pose.y) ||
      !std::isfinite(pose.yaw) || !std::isfinite(vehicle.length) ||
      !std::isfinite(vehicle.width) || !std::isfinite(vehicle.height) ||
      !std::isfinite(vehicle.headroom) || !std::isfinite(vehicle.safety_margin) ||
      vehicle.length <= 0.0 || vehicle.width <= 0.0 || vehicle.height <= 0.0 ||
      vehicle.headroom < 0.0 || vehicle.safety_margin < 0.0) {
    return false;
  }

  // 安全余度通过足迹扩张一次实现，故这里特意不读取 inflated，避免二次膨胀。
  const double half_length = vehicle.length * 0.5 + vehicle.safety_margin;
  const double half_width = vehicle.width * 0.5 + vehicle.safety_margin;
  const double cosine = std::cos(pose.yaw);
  const double sine = std::sin(pose.yaw);
  const double extent_x = std::abs(cosine) * half_length + std::abs(sine) * half_width;
  const double extent_y = std::abs(sine) * half_length + std::abs(cosine) * half_width;
  if (!std::isfinite(half_length) || !std::isfinite(half_width) ||
      !std::isfinite(cosine) || !std::isfinite(sine) || !std::isfinite(extent_x) ||
      !std::isfinite(extent_y)) {
    return false;
  }
  int center_row = 0;
  int center_col = 0;
  if (!worldToCellSafe(cm, pose.x, pose.y, center_row, center_col) ||
      !cm.inBounds(center_row, center_col)) {
    return false;
  }
  const double center_ground = cm.ground_z[cm.index(center_row, center_col)];
  if (!std::isfinite(center_ground)) {
    if (blocked) blocked->push_back({center_row, center_col});
    return false;
  }
  // 车辆姿态以中心地面为参考，整块足迹均以同一车顶高度检查净空。
  const double vehicle_top = center_ground + vehicle.lethalHeight();
  if (!std::isfinite(vehicle_top)) return false;

  // 先扫描旋转矩形包围盒，再用分离轴定理只保留真实相交格，避免稀疏采样漏过角落。
  int first_row = 0;
  int first_col = 0;
  int last_row = 0;
  int last_col = 0;
  const double min_x = std::nextafter(pose.x - extent_x,
                                      -std::numeric_limits<double>::infinity());
  const double min_y = std::nextafter(pose.y - extent_y,
                                      -std::numeric_limits<double>::infinity());
  const double max_x = std::nextafter(pose.x + extent_x,
                                      std::numeric_limits<double>::infinity());
  const double max_y = std::nextafter(pose.y + extent_y,
                                      std::numeric_limits<double>::infinity());
  if (!worldToCellSafe(cm, min_x, min_y, first_row, first_col) ||
      !worldToCellSafe(cm, max_x, max_y, last_row, last_col) ||
      first_row < 0 || first_col < 0 || last_row >= cm.rows || last_col >= cm.cols) {
    return false;
  }

  const double cell_half = cm.resolution * 0.5;
  const double cell_on_obb_axis = cell_half * (std::abs(cosine) + std::abs(sine));
  bool free = true;
  for (int row = first_row; row <= last_row; ++row) {
    for (int col = first_col; col <= last_col; ++col) {
      double cell_x = 0.0;
      double cell_y = 0.0;
      cm.cellToWorld(row, col, cell_x, cell_y);
      const double dx = cell_x - pose.x;
      const double dy = cell_y - pose.y;
      const bool overlaps =
          std::abs(dx) <= extent_x + cell_half &&
          std::abs(dy) <= extent_y + cell_half &&
          std::abs(dx * cosine + dy * sine) <= half_length + cell_on_obb_axis &&
          std::abs(-dx * sine + dy * cosine) <= half_width + cell_on_obb_axis;
      if (overlaps && !rawCellFree(cm, row, col, vehicle_top)) {
        if (!blocked) return false;
        blocked->push_back({row, col});
        free = false;
      }
    }
  }
  return free;
}

bool isPoseFree(const Costmap& cm, const Vehicle& vehicle, const PathPoint& pose) {
  return checkPoseFree(cm, vehicle, pose);
}

static std::vector<PathPoint> planGridAStarWithSnap(const Costmap& cm, double sx,
                                                    double sy, double gx, double gy,
                                                    double max_snap_distance,
                                                    const Vehicle* vehicle = nullptr,
                                                    double time_limit_s = 0.0,
                                                    SearchDiagnostics* diagnostic = nullptr) {
  SearchDiagnostics local_diagnostic;
  if (!diagnostic) diagnostic = &local_diagnostic;
  if (!hasMapStorage(cm) || !std::isfinite(sx) || !std::isfinite(sy) ||
      !std::isfinite(gx) || !std::isfinite(gy) ||
      !std::isfinite(max_snap_distance) || max_snap_distance < 0.0) {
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
  const auto cellFree = [&](int row, int col) {
    if (!gridCellFree(cm, row, col)) return false;
    if (!vehicle) return true;
    return rawCellFree(cm, row, col,
        cm.ground_z[cm.index(row, col)] + vehicle->lethalHeight());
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
    if (sweepLineFree(cm, *vehicle, from, to)) return {from, to};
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
      const float next_g = current_g + distance * static_cast<float>(1.0 + extra_cost);
      if (next_g >= g_cost[next_index] - 1e-6F) continue;
      // 每条候选边沿行驶方向检查整车足迹与净空；碰撞只淘汰此边，搜索继续绕行。
      if (vehicle && !sweepLineFree(cm, *vehicle, position(row, col),
                                     position(next_row, next_col))) {
        diagnostic->reject(position(next_row, next_col));
        continue;
      }
      g_cost[next_index] = next_g;
      parent[next_index] = current_index;
      open.emplace(next_g + heuristic(next_row, next_col), next_g, next_row,
                   next_col);
    }
  }
  return {};
}

std::vector<PathPoint> planGridAStar(const Costmap& cm, double sx, double sy,
                                     double gx, double gy) {
  // 独立栅格接口保持固定 2m 上限；正式路径接口按 PlannerOptions::snap_distance。
  return planGridAStarWithSnap(cm, sx, sy, gx, gy, 2.0);
}

bool autoGoals(const Costmap& cm, const Vehicle& vehicle, PathPoint& start,
               PathPoint& goal) {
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
      if (!gridCellFree(cm, row, col)) continue;
      double x = 0.0;
      double y = 0.0;
      cm.cellToWorld(row, col, x, y);
      vehicle_free[cell] = isPoseFree(cm, safe_vehicle, {x, y, 0.0, 0.0}) ? 1 : 0;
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
      !isPoseFree(cm, vehicle, checked_start) || !isPoseFree(cm, vehicle, checked_goal)) {
    return false;
  }
  // 保留 NaN 语义，调用方可在有中间点时按相邻路径点推导航向。
  start = poseWithGround(cm, {sx, sy, missingHeight, 0.0});
  goal = poseWithGround(cm, {gx, gy, missingHeight, 0.0});
  return true;
}

std::vector<WaypointCheck> checkWaypoints(const Costmap& cm, const Vehicle& vehicle,
                                         const std::vector<PathPoint>& waypoints,
                                         const PlannerOptions& options) {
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
    check.requested_valid = checkPoseFree(cm, vehicle, pose, &check.blocked_cells);
    check.valid = snapPose(cm, vehicle, pose, options, check.explicit_yaw, check.accepted);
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

PlanResult planWaypoints(const Costmap& cm, const Vehicle& vehicle,
                         const std::vector<PathPoint>& waypoints,
                         const PlannerOptions& options) {
  PlanResult result;
  if (!hasMapStorage(cm)) {
    result.message = "代价地图数据不完整，无法规划";
    return result;
  }
  if (waypoints.size() < 2) {
    result.message = "至少需要起点和终点";
    return result;
  }
  if (options.planner != "hybrid" && options.planner != "grid") {
    result.message = "未知规划器：" + options.planner;
    return result;
  }

  result.checks = checkWaypoints(cm, vehicle, waypoints, options);
  std::vector<PathPoint> snapped;
  snapped.reserve(waypoints.size());
  for (size_t i = 0; i < result.checks.size(); ++i) {
    const auto& check = result.checks[i];
    if (!check.valid) {
      if (result.failed_waypoint < 0) {
        result.failed_waypoint = static_cast<int>(i);
        const std::string name = i == 0 ? "起点" :
            i + 1 == waypoints.size() ? "终点" : "中间点 " + std::to_string(i);
        result.message = name + "（第 " + std::to_string(i + 1) +
                         " 个路径点）预检失败：" + check.reason;
      }
    } else {
      snapped.push_back(check.accepted);
    }
  }
  if (result.failed_waypoint >= 0) return result;
  result.waypoints = snapped;

  PathPoint current = snapped.front();
  bool used_reference = options.planner == "grid";
  std::vector<PathPoint> full_path;
  for (size_t segment = 0; segment + 1 < snapped.size(); ++segment) {
    const PathPoint& target = snapped[segment + 1];
    std::vector<PathPoint> section;
    SearchDiagnostics hybrid_diagnostic, grid_diagnostic;
    bool section_reference = options.planner == "grid";
    if (!section_reference) {
      section = planHybrid(cm, vehicle, current, target, options,
                           result.checks[segment + 1].explicit_yaw,
                           &hybrid_diagnostic);
    }
    if (section.empty()) {
      section = planGridAStarWithSnap(cm, current.x, current.y, target.x, target.y,
                                      options.snap_distance, &vehicle,
                                      options.time_limit_s, &grid_diagnostic);
      section_reference = true;
      if (!section.empty()) {
        section.front().yaw = current.yaw;
        if (result.checks[segment + 1].explicit_yaw) section.back().yaw = target.yaw;
        if (!referencePathSafe(cm, vehicle, section)) {
          grid_diagnostic.stop = "最终整车路径复核未通过";
          section.clear();
        }
      }
    }
    if (section.empty()) {
      std::ostringstream stream;
      stream << "第 " << (segment + 1) << "/" << (snapped.size() - 1)
             << " 段规划失败：";
      if (options.planner == "hybrid") {
        stream << hybrid_diagnostic.describe("Hybrid") << "；";
      }
      stream << grid_diagnostic.describe("整车栅格参考搜索")
             << "。端点预检通过不代表两点之间可达";
      result.message = stream.str();
      result.failed_segment = static_cast<int>(segment);
      result.path.clear();
      return result;
    }

    for (auto& pose : section) pose = poseWithGround(cm, pose);
    if (options.smooth) {
      const auto smoothed = smoothCurvaturePath(cm, vehicle, section);
      if (referencePathSafe(cm, vehicle, smoothed)) section = smoothed;
    }
    if (full_path.empty()) {
      full_path.insert(full_path.end(), section.begin(), section.end());
    } else {
      const size_t begin =
          std::hypot(full_path.back().x - section.front().x,
                     full_path.back().y - section.front().y) < 1e-6
              ? 1
              : 0;
      full_path.insert(full_path.end(), section.begin() + begin, section.end());
    }
    current = section.back();
    // 自动航向的候选只用于放车预检；下一段从路径实际到达位姿继续，
    // 不强行旋回候选朝向。waypoints 保持吸附目标语义，实际位姿保存在 path。
    used_reference = used_reference || section_reference;
  }

  if (full_path.empty()) {
    result.message = "规划结果为空";
    return result;
  }
  for (auto& pose : full_path) pose = poseWithGround(cm, pose);
  result.success = true;
  result.fallback = used_reference;
  result.path = std::move(full_path);
  if (used_reference) {
    result.message =
        "已返回经过车辆足迹碰撞检查的栅格参考路径；该路径不保证满足最小转弯半径";
  } else {
    result.message = "Hybrid A* 曲率路径规划成功";
  }
  return result;
}

}  // namespace pcdnav
