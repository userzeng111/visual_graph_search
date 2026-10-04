#include "detail/planning.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <tuple>
#include <vector>

namespace pcdnav::algorithm_detail {
namespace {
constexpr double kPi = 3.14159265358979323846;
}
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
         (!cm.source_grid || (std::isfinite(cm.source_origin_x) && std::isfinite(cm.source_origin_y) &&
                              cm.source_col_offset>=0 && cm.source_row_offset>=0)) &&
         cm.resolution > 0.0 &&
         cm.region.size() == count && cm.lethal.size() == count &&
         cm.inflated.size() == count && cm.ground_z.size() == count &&
         cm.ceiling_z.size() == count;
}

bool worldToCellSafe(const Costmap& cm, double x, double y, int& row, int& col) {
  if (!hasMapStorage(cm) || !std::isfinite(x) || !std::isfinite(y)) return false;
  const long double grid_col =
      (static_cast<long double>(x) - static_cast<long double>(cm.source_grid?cm.source_origin_x:cm.origin_x)) /
      static_cast<long double>(cm.resolution);
  const long double grid_row =
      (static_cast<long double>(y) - static_cast<long double>(cm.source_grid?cm.source_origin_y:cm.origin_y)) /
      static_cast<long double>(cm.resolution);
  const long double min_int = static_cast<long double>(std::numeric_limits<int>::min());
  const long double max_int = static_cast<long double>(std::numeric_limits<int>::max());
  const int col_offset=cm.source_grid?cm.source_col_offset:0;
  const int row_offset=cm.source_grid?cm.source_row_offset:0;
  if (!std::isfinite(grid_col) || !std::isfinite(grid_row) ||
      grid_col-col_offset < min_int || grid_col-col_offset > max_int ||
      grid_row-row_offset < min_int || grid_row-row_offset > max_int) {
    return false;
  }
  col = static_cast<int>(std::floor(grid_col)-col_offset);
  row = static_cast<int>(std::floor(grid_row)-row_offset);
  return true;
}

bool groundAtSafe(const Costmap& cm, double x, double y, double& ground) {
  int row = 0;
  int col = 0;
  if (!worldToCellSafe(cm, x, y, row, col) || !cm.inBounds(row, col)) return false;
  ground = cm.ground_z[cm.index(row, col)];
  return std::isfinite(ground);
}

bool gridCellFree(const Costmap& cm, int row, int col) {
  if (!hasMapStorage(cm) || !cm.inBounds(row, col)) return false;
  const int id = cm.index(row, col);
  const uint8_t region = cm.region[static_cast<size_t>(id)];
  return region != 1 && region != 2 && region != 5 && region != 6 && region != 7 &&
         cm.lethal[static_cast<size_t>(id)] == 0 &&
         cm.inflated[static_cast<size_t>(id)] == 0 &&
         std::isfinite(cm.ground_z[static_cast<size_t>(id)]);
}

PathPoint poseWithGround(const Costmap& cm, PathPoint pose) {
  if (!groundAtSafe(cm, pose.x, pose.y, pose.z)) pose.z = missingHeight;
  return pose;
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
                    double curvature, const VehicleTraversal& traversal,
                    double* low_exposure) {
  const double spacing = std::max(0.05, cm.resolution * 0.5);
  const int samples = std::max(1, static_cast<int>(std::ceil(
      std::abs(signed_length) / spacing)));
  for (int i = 0; i <= samples; ++i) {
    PathPoint sample = advanceCurve(
        pose, signed_length * static_cast<double>(i) / samples, curvature);
    sample = poseWithGround(cm, sample);
    double low_fraction = 0.0;
    if (!std::isfinite(sample.z) ||
        !traversal.poseFree(vehicle, sample, nullptr, &low_fraction)) return false;
    if (low_exposure) {
      const double weight = (i == 0 || i == samples) ? 0.5 : 1.0;
      *low_exposure += std::abs(signed_length) / samples * low_fraction * weight;
    }
  }
  return true;
}

bool sweepLineFree(const Costmap& cm, const Vehicle& vehicle,
                   const PathPoint& from, const PathPoint& to,
                   const VehicleTraversal& traversal,
                   double* low_exposure) {
  const double dx = to.x - from.x;
  const double dy = to.y - from.y;
  const double distance = std::hypot(dx, dy);
  if (distance < 1e-9) return traversal.poseFree(vehicle, poseWithGround(cm, from));
  const double yaw = std::atan2(dy, dx);
  const int samples = std::max(
      1, static_cast<int>(std::ceil(distance / std::max(0.05, cm.resolution * 0.5))));
  for (int i = 0; i <= samples; ++i) {
    const double t = static_cast<double>(i) / samples;
    PathPoint sample{from.x + dx * t, from.y + dy * t, yaw, 0.0};
    sample = poseWithGround(cm, sample);
    double low_fraction = 0.0;
    if (!std::isfinite(sample.z) ||
        !traversal.poseFree(vehicle, sample, nullptr, &low_fraction)) return false;
    if (low_exposure) {
      const double weight = (i == 0 || i == samples) ? 0.5 : 1.0;
      *low_exposure += distance / samples * low_fraction * weight;
    }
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
    const PathPoint predicted = advanceCurve(from, signed_length, 0.0);
    return std::hypot(predicted.x - to.x, predicted.y - to.y) < 1e-4 &&
           std::abs(yawDifference(predicted.yaw, to.yaw)) < 1e-4;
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
              const PlannerOptions& options, bool explicit_yaw,
              const VehicleTraversal& traversal, PathPoint& snapped) {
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
      if (traversal.poseFree(vehicle, candidate)) {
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
                       const std::vector<PathPoint>& path,
                       const VehicleTraversal& traversal) {
  if (path.empty()) return false;
  for (const auto& pose : path) {
    const PathPoint projected = poseWithGround(cm, pose);
    if (!std::isfinite(projected.z) || !traversal.poseFree(vehicle, projected)) {
      return false;
    }
  }
  for (size_t i = 1; i < path.size(); ++i) {
    if (!sweepLineFree(cm, vehicle, path[i - 1], path[i], traversal)) return false;
  }
  return true;
}

double pathLowExposure(const Costmap& cm, const Vehicle& vehicle,
                      const std::vector<PathPoint>& path,
                      const VehicleTraversal& traversal, bool use_curves,
                      bool& touched_low, size_t begin,
                      size_t end) {
  double exposure = 0.0;
  touched_low = false;
  if (path.empty() || begin >= path.size()) {
    return path.empty() ? std::numeric_limits<double>::infinity() : 0.0;
  }
  end = std::min(end, path.size() - 1);
  if (begin > end) return 0.0;
  for (size_t i = begin; i <= end; ++i) {
    const auto& pose = path[i];
    double fraction = 0.0;
    if (!traversal.poseFree(vehicle, pose, nullptr, &fraction)) {
      return std::numeric_limits<double>::infinity();
    }
    touched_low = touched_low || fraction > 0.0;
  }
  for (size_t i = begin + 1; i <= end; ++i) {
    bool safe = false;
    if (use_curves) {
      double signed_length = 0.0;
      double curvature = 0.0;
      if (!makeConstantCurve(path[i - 1], path[i], vehicle, signed_length,
                             curvature)) {
        return std::numeric_limits<double>::infinity();
      }
      safe = sweepCurveFree(cm, vehicle, path[i - 1], signed_length, curvature,
                            traversal, &exposure);
    } else {
      safe = sweepLineFree(cm, vehicle, path[i - 1], path[i], traversal,
                           &exposure);
    }
    if (!safe) {
      return std::numeric_limits<double>::infinity();
    }
  }
  touched_low = touched_low || exposure > 1e-9;
  return exposure;
}

VehicleTraversal::VehicleTraversal(const Costmap& map, bool allow_low)
    : map_(map), allow_low_(allow_low) {}

bool VehicleTraversal::lowOnlyCell(int id) const {
    const size_t count = static_cast<size_t>(map_.rows) * map_.cols;
    if (id < 0 || static_cast<size_t>(id) >= count ||
        map_.layer_mask.size() != count || map_.non_low_ceiling_z.size() != count ||
        map_.ground_z.size() != count || map_.region.size() != count) return false;
    constexpr uint8_t ground = 1U << 0;
    constexpr uint8_t body = 1U << 1;
    constexpr uint8_t low = 1U << 2;
    constexpr uint8_t unknown = 1U << 5;
    constexpr uint8_t terrain = 1U << 6;
    constexpr uint8_t pending = 1U << 7;
    const uint8_t layers = map_.layer_mask[static_cast<size_t>(id)];
    if ((layers & low) == 0 || (layers & (ground | body | unknown | terrain | pending)) != 0 ||
        map_.region[static_cast<size_t>(id)] != 2 ||
        !std::isfinite(map_.ground_z[static_cast<size_t>(id)]) ||
        std::isnan(map_.non_low_ceiling_z[static_cast<size_t>(id)])) return false;
    return map_.unclassified.empty() ||
           (map_.unclassified.size() == count &&
            map_.unclassified[static_cast<size_t>(id)] == 0);
  }

bool VehicleTraversal::rawCellFree(int row, int col, double vehicle_top,
                   int* low_cells) const {
    if (!hasMapStorage(map_) || !map_.inBounds(row, col)) return false;
    const int id = map_.index(row, col);
    const uint8_t region = map_.region[static_cast<size_t>(id)];
    const bool low = allow_low_ && lowOnlyCell(id);
    if (region == 1 || region == 5 || region == 6 || region == 7 ||
        (region == 2 && !low) || (map_.lethal[static_cast<size_t>(id)] != 0 && !low) ||
        !std::isfinite(map_.ground_z[static_cast<size_t>(id)])) return false;
    const double ceiling = low ? map_.non_low_ceiling_z[static_cast<size_t>(id)]
                               : map_.ceiling_z[static_cast<size_t>(id)];
    // 只接受足够高的有限顶面或正无穷；NaN 和负无穷均表示净空未确认。
    if (!(std::isfinite(ceiling) ? ceiling >= vehicle_top - 1e-9
                                 : ceiling == std::numeric_limits<double>::infinity())) {
      return false;
    }
    if (low_cells && low) ++*low_cells;
    return true;
  }

bool VehicleTraversal::gridCellFree(int row, int col, const Vehicle* vehicle) const {
    if (!hasMapStorage(map_) || !map_.inBounds(row, col)) return false;
    const int id = map_.index(row, col);
    const bool free = vehicle
        ? rawCellFree(row, col, map_.ground_z[static_cast<size_t>(id)] + vehicle->lethalHeight())
        : (map_.region[static_cast<size_t>(id)] != 1 &&
           map_.region[static_cast<size_t>(id)] != 2 &&
           map_.region[static_cast<size_t>(id)] != 5 &&
           map_.region[static_cast<size_t>(id)] != 6 &&
           map_.region[static_cast<size_t>(id)] != 7 &&
           map_.lethal[static_cast<size_t>(id)] == 0 &&
           std::isfinite(map_.ground_z[static_cast<size_t>(id)]));
    if (!free) return false;
    if (map_.inflated[static_cast<size_t>(id)] == 0) return true;
    if (!allow_low_ || !vehicle || !inflationFromLowOnly(row, col, *vehicle)) return false;
    return true;
  }

bool VehicleTraversal::poseFree(const Vehicle& vehicle, const PathPoint& pose,
                std::vector<std::array<int, 2>>* blocked,
                double* low_fraction) const {
    if (low_fraction) *low_fraction = 0.0;
    if (!std::isfinite(pose.x) || !std::isfinite(pose.y) ||
        !std::isfinite(pose.yaw) || !std::isfinite(vehicle.length) ||
        !std::isfinite(vehicle.width) || !std::isfinite(vehicle.height) ||
        !std::isfinite(vehicle.headroom) || !std::isfinite(vehicle.safety_margin) ||
        vehicle.length <= 0.0 || vehicle.width <= 0.0 || vehicle.height <= 0.0 ||
        vehicle.headroom < 0.0 || vehicle.safety_margin < 0.0) return false;
    const double half_length = vehicle.length * 0.5 + vehicle.safety_margin;
    const double half_width = vehicle.width * 0.5 + vehicle.safety_margin;
    const double cosine = std::cos(pose.yaw);
    const double sine = std::sin(pose.yaw);
    const double extent_x = std::abs(cosine) * half_length + std::abs(sine) * half_width;
    const double extent_y = std::abs(sine) * half_length + std::abs(cosine) * half_width;
    if (!std::isfinite(half_length) || !std::isfinite(half_width) ||
        !std::isfinite(cosine) || !std::isfinite(sine) ||
        !std::isfinite(extent_x) || !std::isfinite(extent_y)) return false;

    int center_row = 0, center_col = 0;
    if (!worldToCellSafe(map_, pose.x, pose.y, center_row, center_col) ||
        !map_.inBounds(center_row, center_col)) return false;
    const double center_ground = map_.ground_z[map_.index(center_row, center_col)];
    if (!std::isfinite(center_ground)) {
      if (blocked) blocked->push_back({center_row, center_col});
      return false;
    }
    const double vehicle_top = center_ground + vehicle.lethalHeight();
    if (!std::isfinite(vehicle_top)) return false;

    int first_row = 0, first_col = 0, last_row = 0, last_col = 0;
    const double min_x = std::nextafter(pose.x - extent_x,
                                        -std::numeric_limits<double>::infinity());
    const double min_y = std::nextafter(pose.y - extent_y,
                                        -std::numeric_limits<double>::infinity());
    const double max_x = std::nextafter(pose.x + extent_x,
                                        std::numeric_limits<double>::infinity());
    const double max_y = std::nextafter(pose.y + extent_y,
                                        std::numeric_limits<double>::infinity());
    if (!worldToCellSafe(map_, min_x, min_y, first_row, first_col) ||
        !worldToCellSafe(map_, max_x, max_y, last_row, last_col) ||
        first_row < 0 || first_col < 0 || last_row >= map_.rows || last_col >= map_.cols) {
      return false;
    }
    const double cell_half = map_.resolution * 0.5;
    const double cell_on_obb_axis = cell_half * (std::abs(cosine) + std::abs(sine));
    int low_count = 0, touched = 0;
    bool free = true;
    for (int row = first_row; row <= last_row; ++row) {
      for (int col = first_col; col <= last_col; ++col) {
        double cell_x = 0.0, cell_y = 0.0;
        map_.cellToWorld(row, col, cell_x, cell_y);
        const double dx = cell_x - pose.x, dy = cell_y - pose.y;
        const bool overlaps = std::abs(dx) <= extent_x + cell_half &&
            std::abs(dy) <= extent_y + cell_half &&
            std::abs(dx * cosine + dy * sine) <= half_length + cell_on_obb_axis &&
            std::abs(-dx * sine + dy * cosine) <= half_width + cell_on_obb_axis;
        if (!overlaps) continue;
        ++touched;
        int cell_low = 0;
        if (!rawCellFree(row, col, vehicle_top, &cell_low)) {
          if (!blocked) return false;
          blocked->push_back({row, col});
          free = false;
        }
        low_count += cell_low;
      }
    }
    if (low_fraction && touched > 0) {
      *low_fraction = static_cast<double>(low_count) / touched;
    }
    return free;
  }

bool VehicleTraversal::allowLow() const { return allow_low_; }

bool VehicleTraversal::inflationFromLowOnly(int row, int col, const Vehicle& vehicle) const {
    if (!std::isfinite(vehicle.length) || !std::isfinite(vehicle.width) ||
        !std::isfinite(vehicle.safety_margin) || vehicle.length <= 0.0 ||
        vehicle.width <= 0.0 || vehicle.safety_margin < 0.0) return false;
    const double radius = vehicle.inflationRadius();
    if (!std::isfinite(radius) || radius <= 0.0) return false;
    const double cells_value = std::ceil(radius / map_.resolution);
    if (!std::isfinite(cells_value) || cells_value > std::max(map_.rows, map_.cols)) {
      return false;
    }
    const int cells = static_cast<int>(cells_value);
    bool found = false;
    for (int dr = -cells; dr <= cells; ++dr) {
      for (int dc = -cells; dc <= cells; ++dc) {
        if (static_cast<long long>(dr) * dr + static_cast<long long>(dc) * dc >
            static_cast<long long>(cells) * cells) continue;
        const int rr = row + dr;
        const int cc = col + dc;
        if (!map_.inBounds(rr, cc)) continue;
        const int source = map_.index(rr, cc);
        if (map_.lethal[static_cast<size_t>(source)] == 0) continue;
        if (!lowOnlyCell(source)) return false;
        found = true;
      }
    }
    return found;
  }

}

namespace pcdnav {
bool isPoseFree(const Costmap& cm, const Vehicle& vehicle, const PathPoint& pose) {
  return algorithm_detail::VehicleTraversal(cm, false).poseFree(vehicle, pose);
}
}
