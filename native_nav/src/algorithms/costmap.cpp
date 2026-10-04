#include "pcdnav/algorithms/costmap.hpp"
#include "pcdnav/parallel.hpp"
#include "detail/cloud_geometry.hpp"
#include "detail/ground_support.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>
namespace pcdnav {
namespace {
using namespace algorithm_detail;
constexpr std::uint8_t layerBit(std::uint8_t region) {
  return static_cast<std::uint8_t>(std::uint8_t{1} << region);
}
void validateCostmapOptions(const PipelineOptions& options) {
  if (!std::isfinite(options.resolution) || options.resolution <= 0.0 ||
      !std::isfinite(options.ground.voxel_xy) || options.ground.voxel_xy <= 0.0 ||
      !std::isfinite(options.ground.classification_threshold) ||
      options.ground.classification_threshold <= 0.0 ||
      options.ground.classification_threshold > options.ground.inlier_threshold ||
      !std::isfinite(options.ground.support_radius) ||
      options.ground.support_radius < 0.0 ||
      !std::isfinite(options.ground.max_step) || options.ground.max_step < 0.0 ||
      !std::isfinite(options.obstacle_ground_radius) ||
      options.obstacle_ground_radius < 0.0 ||
      options.min_points_per_cell <= 0 || options.min_points_per_cell > 65535 || options.vehicle.length <= 0.0 ||
      options.vehicle.width <= 0.0 || options.vehicle.height <= 0.0 ||
      options.vehicle.headroom < 0.0 || options.vehicle.safety_margin < 0.0 ||
      options.normalize_max_cells < 1 || options.normalize_max_cells > 4 ||
      options.normalize_max_points < 1 || options.normalize_max_points > 12 ||
      !std::isfinite(options.normalize_max_depth) || options.normalize_max_depth <= 0.0 ||
      options.normalize_max_depth > 0.12 || options.normalize_min_neighbors < 5 ||
      options.normalize_min_neighbors > 8 || options.ghost_max_cells < 1 ||
      options.ghost_max_cells > 4 || options.ghost_max_points < 1 ||
      options.ghost_max_points > 12 || !std::isfinite(options.ghost_max_depth) ||
      options.ghost_max_depth <= 0.0 || options.ghost_max_depth > 0.18 ||
      options.ghost_min_neighbors < 4 || options.ghost_min_neighbors > 8 ||
      options.ghost_mean_neighbors < 5 || options.ghost_mean_neighbors > 8 ||
      options.completion_max_cells < 1 || options.completion_max_cells > 9 ||
      !std::isfinite(options.completion_max_span) || options.completion_max_span <= 0.0 ||
      options.completion_max_span > 1.0) {
    throw std::invalid_argument("代价地图参数无效");
  }
}
void initializeCostmapStorage(Costmap& map, std::size_t count) {
  map.region.assign(count, 5);
  map.lethal.assign(count, 1);
  map.inflated.assign(count, 0);
  map.ground_z.assign(count, missingHeight);
  map.reference_ground_z.assign(count, missingHeight);
  map.ceiling_z.assign(count, missingHeight);
  map.non_low_ceiling_z.assign(count, missingHeight);
  map.cost.assign(count, 100.0);
  map.ground_patch.assign(count, -1);
  map.ground_surface.assign(count, -1);
  map.ground_model_cell.assign(count, -1);
  map.ground_evidence.assign(count, 0);
  map.layer_mask.assign(count, layerBit(5));
  map.unclassified.assign(count, 0);
  map.occupied.assign(count, 0);
  map.low_points = makeCloud();
  map.body_points = makeCloud();
  map.high_points = makeCloud();
  map.unclassified_points = makeCloud();
  map.normalized_ground_points = makeCloud();
  map.removed_ghost_points = makeCloud();
}
void inflateCostmap(Costmap& map, const PipelineOptions& options) {
  const int inflate_cells = static_cast<int>(
      std::ceil(options.vehicle.inflationRadius() / map.resolution));
  if (inflate_cells > 0) {
    for (int row = 0; row < map.rows; ++row) {
      for (int col = 0; col < map.cols; ++col) {
        if (!map.lethal[static_cast<std::size_t>(map.index(row, col))]) continue;
        for (int dr = -inflate_cells; dr <= inflate_cells; ++dr) {
          for (int dc = -inflate_cells; dc <= inflate_cells; ++dc) {
            if (dr * dr + dc * dc > inflate_cells * inflate_cells) continue;
            const int rr = row + dr;
            const int cc = col + dc;
            if (!map.inBounds(rr, cc)) continue;
            const int id = map.index(rr, cc);
            if (!std::isfinite(map.ground_z[static_cast<std::size_t>(id)]) ||
                map.lethal[static_cast<std::size_t>(id)]) {
              continue;
            }
            map.inflated[static_cast<std::size_t>(id)] = 1;
            if (map.region[static_cast<std::size_t>(id)] == 0 ||
                map.region[static_cast<std::size_t>(id)] == 3) {
              map.region[static_cast<std::size_t>(id)] = 4;
              map.cost[static_cast<std::size_t>(id)] = 35.0;
            }
          }
        }
      }
    }
  }
}
void makeUnknownCostmap(Costmap& map) {
  map.rows = 1;
  map.cols = 1;
  map.region.assign(1, 5);
  map.lethal.assign(1, 1);
  map.inflated.assign(1, 0);
  map.base_region.assign(1, 5);
  map.layer_mask.assign(1, layerBit(5));
  map.unclassified.assign(1, 0);
  map.occupied.assign(1, 0);
  map.ground_z.assign(1, missingHeight);
  map.reference_ground_z.assign(1, missingHeight);
  map.ceiling_z.assign(1, missingHeight);
  map.non_low_ceiling_z.assign(1, missingHeight);
  map.cost.assign(1, 100.0);
  map.ground_patch.assign(1, -1);
  map.ground_surface.assign(1, -1);
  map.ground_model_cell.assign(1, -1);
  map.ground_evidence.assign(1, 0);
  map.low_points = makeCloud();
  map.body_points = makeCloud();
  map.high_points = makeCloud();
  map.unclassified_points = makeCloud();
  map.normalized_ground_points = makeCloud();
  map.removed_ghost_points = makeCloud();
}
int firstCellInside(double start, double origin, double resolution) {
  return static_cast<int>(std::ceil((start - origin) / resolution - 0.5));
}
int lastCellInside(double end, double origin, double resolution) {
  return static_cast<int>(std::ceil((end - origin) / resolution - 0.5)) - 1;
}
}
using namespace algorithm_detail;
Costmap CostmapAdapter::convert(const CloudPtr& cloud, const GroundResult& ground,
                               const PipelineOptions& options) {
  validateCostmapOptions(options);

  using Clock = std::chrono::steady_clock;
  const auto classification_started = Clock::now();
  const std::size_t classification_input_points =
      (ground.ground ? ground.ground->size() : 0U) +
      (ground.obstacles ? ground.obstacles->size() : 0U);
  Costmap map;
  map.resolution = options.resolution;
  Bounds map_bounds = cloudBounds(cloud);
  const auto includeBounds = [](Bounds& destination, const Bounds& source) {
    if (!source.valid) return;
    if (!destination.valid) {
      destination = source;
      return;
    }
    destination.min_x = std::min(destination.min_x, source.min_x);
    destination.max_x = std::max(destination.max_x, source.max_x);
    destination.min_y = std::min(destination.min_y, source.min_y);
    destination.max_y = std::max(destination.max_y, source.max_y);
  };
  if (ground.post_noise_rejected && !ground.post_noise_rejected->empty()) {
    map_bounds = Bounds{};
    if (ground.ground) includeBounds(map_bounds, cloudBounds(ground.ground));
    if (ground.obstacles) includeBounds(map_bounds, cloudBounds(ground.obstacles));
  }
  if (!map_bounds.valid) {
    makeUnknownCostmap(map);
    const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        Clock::now() - classification_started).count();
    PipelineStageRecord classification;
    classification.stage = "classification";
    classification.elapsed_ms = elapsed;
    classification.input_count = classification_input_points;
    classification.input_kind = "points";
    classification.output_count = map.region.size();
    classification.output_kind = "cells";
    classification.metrics = {{"supported_cells", 0}, {"pending_cells", 0},
                              {"occupied_cells", 0}};
    map.refinement_stages.push_back(std::move(classification));
    const auto appendEmptyRefinement = [&](const char* stage, bool skipped,
                                           const char* input_kind, const char* output_kind) {
      PipelineStageRecord record;
      record.stage = stage;
      record.skipped = skipped;
      record.input_kind = input_kind;
      record.output_kind = output_kind;
      record.metrics = {{"candidate_components", 0}, {"accepted_components", 0},
                        {"accepted_cells", 0}, {"accepted_points", 0},
                        {"rejected_size", 0}, {"rejected_support", 0},
                        {"rejected_height", 0}, {"rejected_neighbours", 0},
                        {"rejected_boundary", 0}, {"rejected_normal", 0},
                        {"rejected_clearance", 0}};
      map.refinement_stages.push_back(std::move(record));
    };
    appendEmptyRefinement("normalization", !options.enable_ground_normalization,
                          "points", "points");
    appendEmptyRefinement("ghost_removal", !options.enable_ground_ghost_removal,
                          "points", "points");
    appendEmptyRefinement("completion", !options.enable_ground_completion,
                          "cells", "cells");
    return map;
  }

  Bounds source_bounds = cloudBounds(cloud);
  if (!source_bounds.valid) source_bounds = map_bounds;
  map.origin_x = map_bounds.min_x - map.resolution;
  map.origin_y = map_bounds.min_y - map.resolution;
  if (ground.post_noise_rejected && !ground.post_noise_rejected->empty()) {
    // 按源栅格整格裁边，保留内部格的世界坐标，避免拒点改变障碍与整车判定。
    const double source_origin_x = source_bounds.min_x - map.resolution;
    const double source_origin_y = source_bounds.min_y - map.resolution;
    const double offset_x=std::floor((map_bounds.min_x-source_bounds.min_x)/map.resolution);
    const double offset_y=std::floor((map_bounds.min_y-source_bounds.min_y)/map.resolution);
    if (!std::isfinite(offset_x) || !std::isfinite(offset_y) || offset_x<0. || offset_y<0. ||
        offset_x>std::numeric_limits<int>::max() || offset_y>std::numeric_limits<int>::max()) {
      throw std::invalid_argument("源栅格裁切偏移超出整数索引范围");
    }
    map.source_grid=true;map.source_origin_x=source_origin_x;map.source_origin_y=source_origin_y;
    map.source_col_offset=static_cast<int>(offset_x);map.source_row_offset=static_cast<int>(offset_y);
    map.origin_x=map.gridX(0.);map.origin_y=map.gridY(0.);
  }
  const double cols = std::ceil((map_bounds.max_x - map.origin_x) / map.resolution) + 1.0;
  const double rows = std::ceil((map_bounds.max_y - map.origin_y) / map.resolution) + 1.0;
  // 先检查浮点尺寸，防止极小分辨率在转换为整数时溢出并绕过范围上限。
  if (!std::isfinite(cols) || !std::isfinite(rows) || cols < 1.0 || rows < 1.0 ||
      cols * rows > 100000000.0) {
    throw std::runtime_error("代价地图范围过大，请增大分辨率");
  }
  map.cols = static_cast<int>(cols);
  map.rows = static_cast<int>(rows);
  const std::size_t count = static_cast<std::size_t>(map.rows) *
                            static_cast<std::size_t>(map.cols);

  initializeCostmapStorage(map, count);

  std::vector<std::uint8_t> supported(count, 0);
  // 每格高程来自距离最近的真实地面点的模型；绝不由无观测目标格自行补面。
  const bool external = static_cast<bool>(ground.terrain);
  std::size_t terrain_count = 0;
  if (external) {
    const auto& terrain = *ground.terrain;
    const double source_origin_x = source_bounds.min_x - map.resolution;
    const double source_origin_y = source_bounds.min_y - map.resolution;
    const double source_cols = std::ceil(
        (source_bounds.max_x - source_origin_x) / map.resolution) + 1.0;
    const double source_rows = std::ceil(
        (source_bounds.max_y - source_origin_y) / map.resolution) + 1.0;
    if (terrain.rows <= 0 || terrain.cols <= 0 ||
        !std::isfinite(terrain.resolution) ||
        std::fabs(terrain.resolution - map.resolution) > 1e-9 ||
        !std::isfinite(terrain.origin_x) || !std::isfinite(terrain.origin_y) ||
        !std::isfinite(source_cols) || !std::isfinite(source_rows) ||
        std::fabs(terrain.origin_x - source_origin_x) > 1e-6 ||
        std::fabs(terrain.origin_y - source_origin_y) > 1e-6 ||
        std::fabs(static_cast<double>(terrain.cols) - source_cols) > 1e-6 ||
        std::fabs(static_cast<double>(terrain.rows) - source_rows) > 1e-6 ||
        static_cast<std::size_t>(terrain.rows) >
            std::numeric_limits<std::size_t>::max() /
                static_cast<std::size_t>(terrain.cols)) {
      throw std::invalid_argument("外部地面模型与源点云的坐标、尺寸或分辨率不一致");
    }
    terrain_count = static_cast<std::size_t>(terrain.rows) *
                    static_cast<std::size_t>(terrain.cols);
    if (terrain_count > static_cast<std::size_t>(std::numeric_limits<int>::max()) ||
        terrain.height.size() != terrain_count ||
        terrain.observed.size() != terrain_count) {
      throw std::invalid_argument("外部地面模型的高程或观测掩码尺寸无效");
    }
  }
  // 内部来源索引统一参与后处理，导出仍分开记录平面块和外部模型格。
  std::vector<int>& support_patch = external ? map.ground_model_cell : map.ground_patch;
  std::vector<int>& support_surface = map.ground_surface;
  std::vector<double> support_distance(count, std::numeric_limits<double>::infinity());
  const int support_cells = static_cast<int>(
      std::ceil(options.ground.support_radius / map.resolution));
  const PatchIndex patch_index = makePatchIndex(
      ground.patches, source_bounds, options.ground.voxel_xy);
  const auto sourceValid = [&](int source) {
    if (source < 0) return false;
    if (external) {
      return static_cast<std::size_t>(source) < terrain_count &&
             ground.terrain->observed[source] != 0 &&
             std::isfinite(ground.terrain->height[source]);
    }
    return static_cast<std::size_t>(source) < ground.patches.size() &&
           ground.patches[source].plane.valid;
  };
  const auto sourceModel = [&](int source,int surface) {
    Plane model;
    if (!sourceValid(source)) return model;
    if (!external) {
      const auto& patch = ground.patches[source];
      if (surface >= 0 && static_cast<std::size_t>(surface) < patch.local_surfaces.size() &&
          patch.local_surfaces[surface].plane.valid) return patch.local_surfaces[surface].plane;
      return patch.plane;
    }
    const auto& raster = *ground.terrain;
    const int row = source / raster.cols,col = source % raster.cols;
    const double height = raster.height[source];
    // 仅对原生高程场求局部差分，用于有限距离高度查询，不重新拟合地面。
    const auto gradient = [&](int dr,int dc) {
      double difference = 0.0;
      int samples = 0;
      for (int sign : {-1,1}) {
        const int rr = row + sign * dr,cc = col + sign * dc;
        if (rr < 0 || cc < 0 || rr >= raster.rows || cc >= raster.cols) continue;
        const int other_id = rr * raster.cols + cc;
        const double other = raster.height[other_id];
        if (raster.observed[other_id] != 0 && std::isfinite(other) &&
            std::fabs(other-height) <= options.ground.max_step) {
          difference += (other-height) / (sign * map.resolution);
          ++samples;
        }
      }
      return samples ? difference / samples : 0.0;
    };
    const double x=raster.origin_x+(static_cast<double>(col)+.5)*raster.resolution;
    const double y=raster.origin_y+(static_cast<double>(row)+.5)*raster.resolution;
    model.a=gradient(0,1);model.b=gradient(1,0);
    model.c=height-model.a*x-model.b*y;model.valid=true;
    return model;
  };
  const auto terrainCellAt = [&](double x, double y) {
    if (!external || !std::isfinite(x) || !std::isfinite(y)) return -1;
    const auto& terrain = *ground.terrain;
    const double col = std::floor((x - terrain.origin_x) / terrain.resolution);
    const double row = std::floor((y - terrain.origin_y) / terrain.resolution);
    if (!std::isfinite(col) || !std::isfinite(row) || col < 0.0 || row < 0.0 ||
        col >= terrain.cols || row >= terrain.rows) {
      return -1;
    }
    return static_cast<int>(row) * terrain.cols + static_cast<int>(col);
  };
  const auto sourcePatchAt = [&](const PointT& point) {
    if (external) {
      const int source = terrainCellAt(point.x, point.y);
      return sourceValid(source)?source:-1;
    }
    const int bx = static_cast<int>(std::floor(
        (static_cast<double>(point.x) - source_bounds.min_x) / options.ground.voxel_xy));
    const int by = static_cast<int>(std::floor(
        (static_cast<double>(point.y) - source_bounds.min_y) / options.ground.voxel_xy));
    // 常规路径直接命中。边界点或外部构造的GroundResult再检查相邻索引，
    // 仍只在常数个粗块内查找，避免对百万地面点线性扫描所有平面。
    for (const auto& offset : {std::pair<int, int>{0, 0},
                               std::pair<int, int>{-1, 0},
                               std::pair<int, int>{1, 0},
                               std::pair<int, int>{0, -1},
                               std::pair<int, int>{0, 1},
                               std::pair<int, int>{-1, -1},
                               std::pair<int, int>{-1, 1},
                               std::pair<int, int>{1, -1},
                               std::pair<int, int>{1, 1}}) {
      const auto found = patch_index.find(bucketKey(bx + offset.first, by + offset.second));
      if (found == patch_index.end()) continue;
      const auto& patch = ground.patches[found->second];
      if (point.x >= patch.x - 1e-6F && point.x <= patch.x + patch.size + 1e-6F &&
          point.y >= patch.y - 1e-6F && point.y <= patch.y + patch.size + 1e-6F) {
        return static_cast<int>(found->second);
      }
    }
    return -1;
  };
  // 建图支撑优先验证两侧已有细面的实际共享边；锚点与回收仍只看原始粗面。
  const std::vector<std::uint8_t> usable_anchor = usableAnchorPatches(
      ground.patches, patch_index, source_bounds, options.ground);
  std::vector<std::uint8_t> usable_patch = usableAnchorPatches(
      ground.patches, patch_index, source_bounds, options.ground, true);
  for (std::size_t patch_id = 0; patch_id < ground.patches.size(); ++patch_id) {
    const auto& patch = ground.patches[patch_id];
    if (!patch.plane.valid || !patch.recovered) continue;
    if (hasContinuousAnchor(patch, patch_index, ground.patches, usable_anchor,
                            source_bounds, options.ground)) {
      usable_patch[patch_id] = 1;
    }
  }

  if (ground.ground) {
    for (const auto& point : ground.ground->points) {
      const int source_patch = sourcePatchAt(point);
      if (!sourceValid(source_patch) ||
          (!external && !usable_patch[static_cast<std::size_t>(source_patch)])) {
        continue;
      }
      const int source_surface = external ? -1 :
          ground.patches[static_cast<std::size_t>(source_patch)].surfaceIndexAt(point.x, point.y);
      int row = 0;
      int col = 0;
      map.worldToCell(point.x, point.y, row, col);
      for (int dr = -support_cells; dr <= support_cells; ++dr) {
        for (int dc = -support_cells; dc <= support_cells; ++dc) {
          const int rr = row + dr;
          const int cc = col + dc;
          if (!map.inBounds(rr, cc)) continue;
          double x = 0.0;
          double y = 0.0;
          map.cellToWorld(rr, cc, x, y);
          const double distance = std::hypot(x - point.x, y - point.y);
          const std::size_t id = static_cast<std::size_t>(map.index(rr, cc));
          // 半径为0表示只在观测点所属栅格内提供支撑；真实点通常不落在格心，
          // 因此不能把0解释为“点与格心必须精确重合”。正半径路径保持原判定。
          if ((options.ground.support_radius == 0.0 ||
               distance <= options.ground.support_radius) &&
              distance < support_distance[id]) {
            supported[id] = 1;
            support_distance[id] = distance;
            support_patch[id] = source_patch;
            support_surface[id] = source_surface;
          }
        }
      }
    }
  }

  for (std::size_t id = 0; id < count; ++id) {
    const int patch_id = support_patch[id];
    if (!supported[id] || !sourceValid(patch_id)) {
      continue;
    }
    double x = 0.0;
    double y = 0.0;
    const int row = static_cast<int>(id / static_cast<std::size_t>(map.cols));
    const int col = static_cast<int>(id % static_cast<std::size_t>(map.cols));
    map.cellToWorld(row, col, x, y);
    // 使用源地面点所属细面（或严格粗种子）外推，不能被目标空细格替换或清除。
    map.ground_z[id] = sourceModel(patch_id,support_surface[id]).height(x,y);
    map.ground_evidence[id] = 2;
    map.reference_ground_z[id] = map.ground_z[id];
    map.ceiling_z[id] = std::numeric_limits<double>::infinity();
    map.non_low_ceiling_z[id] = std::numeric_limits<double>::infinity();
    map.region[id] = 0;
    map.lethal[id] = 0;
    map.cost[id] = 0.0;
    map.layer_mask[id] = layerBit(0);
  }

  if (ground.ground) for (const auto& point : ground.ground->points) {
    int row=0,col=0;map.worldToCell(point.x,point.y,row,col);
    if (!map.inBounds(row,col)) continue;
    const int id=map.index(row,col),source=sourcePatchAt(point);
    if (!std::isfinite(map.ground_z[id]) || !sourceValid(source) || support_patch[id]!=source) continue;
    if (external || support_surface[id]==ground.patches[source].surfaceIndexAt(point.x,point.y))
      map.ground_evidence[id]=1;
  }

  // 道路分量只由实际受支撑的地面格组成。相邻局部面只在公共边界高程连续时
  // 连通；这里不拟合、合并或平滑任何局部平面。
  std::vector<int> road_component(count, -1);
  for (std::size_t id = 0; id < count; ++id) {
    if (support_patch[id] >= 0 && std::isfinite(map.ground_z[id])) {
      road_component[id] = static_cast<int>(id);
    }
  }
  const auto findRoadRoot = [&](int id) {
    int root = id;
    while (road_component[static_cast<std::size_t>(root)] != root) {
      root = road_component[static_cast<std::size_t>(root)];
    }
    while (id != root) {
      const int parent = road_component[static_cast<std::size_t>(id)];
      road_component[static_cast<std::size_t>(id)] = root;
      id = parent;
    }
    return root;
  };
  const auto connectRoadCells = [&](int first, int second, double boundary_x,
                                   double boundary_y) {
    if (road_component[static_cast<std::size_t>(first)] < 0 ||
        road_component[static_cast<std::size_t>(second)] < 0) {
      return;
    }
    const int first_patch = support_patch[static_cast<std::size_t>(first)];
    const int second_patch = support_patch[static_cast<std::size_t>(second)];
    if (!sourceValid(first_patch) || !sourceValid(second_patch)) {
      return;
    }
    const Plane first_plane = sourceModel(first_patch,support_surface[first]);
    const Plane second_plane = sourceModel(second_patch,support_surface[second]);
    const double first_height = first_plane.height(boundary_x,boundary_y);
    const double second_height = second_plane.height(boundary_x,boundary_y);
    if (!first_plane.valid || !second_plane.valid || !std::isfinite(first_height) ||
        !std::isfinite(second_height) ||
        std::fabs(first_height - second_height) > options.ground.max_step) {
      return;
    }
    const int first_root = findRoadRoot(first);
    const int second_root = findRoadRoot(second);
    if (first_root != second_root) {
      road_component[static_cast<std::size_t>(second_root)] = first_root;
    }
  };
  for (int row = 0; row < map.rows; ++row) {
    for (int col = 0; col < map.cols; ++col) {
      const int id = map.index(row, col);
      if (col + 1 < map.cols) {
        const double boundary_x = map.gridX(col+1);
        const double boundary_y = map.gridY(row+.5);
        connectRoadCells(id, map.index(row, col + 1), boundary_x, boundary_y);
      }
      if (row + 1 < map.rows) {
        const double boundary_x = map.gridX(col+.5);
        const double boundary_y = map.gridY(row+1);
        connectRoadCells(id, map.index(row + 1, col), boundary_x, boundary_y);
      }
    }
  }
  for (std::size_t id = 0; id < count; ++id) {
    if (road_component[id] >= 0) road_component[id] = findRoadRoot(static_cast<int>(id));
  }

  const int minimum_points = std::max(1, options.min_points_per_cell);
  std::vector<std::uint16_t> low(count, 0);
  std::vector<std::uint16_t> body(count, 0);
  std::vector<std::uint16_t> high(count, 0);
  const auto add = [minimum_points](std::uint16_t& value) {
    if (value < static_cast<std::uint16_t>(std::min(minimum_points, 65535))) {
      ++value;
    }
  };
  const double low_height = 0.30;
  const double clearance = options.vehicle.lethalHeight();
  const double reference_padding = .5 * std::hypot(map.resolution, map.resolution);
  const auto localPatchAt = [&](const PointT& point) {
    if (external) return sourcePatchAt(point);
    const int bx = static_cast<int>(std::floor(
        (static_cast<double>(point.x) - source_bounds.min_x) / options.ground.voxel_xy));
    const int by = static_cast<int>(std::floor(
        (static_cast<double>(point.y) - source_bounds.min_y) / options.ground.voxel_xy));
    const auto found = patch_index.find(bucketKey(bx, by));
    if (found == patch_index.end() || !usable_patch[found->second]) return -1;
    return static_cast<int>(found->second);
  };
  struct ReferenceCandidate {
    int component = -1;
    int patch = -1;
    int support = -1;
    int surface = -1;
    double distance = std::numeric_limits<double>::infinity();
  };
  struct ReferenceChoice {
    bool has_candidate = false;
    bool valid = false;
    bool needs_point_check = false;
    int patch = -1;
    int support = -1;
    int surface = -1;
    double distance = std::numeric_limits<double>::infinity();
  };
  std::unordered_map<BucketKey, ReferenceChoice> reference_cache;
  reference_cache.reserve(std::min<std::size_t>(count / 16U + 1U, 1048576U));
  const auto referenceCacheKey = [](int id, int local_patch) {
    return (static_cast<BucketKey>(static_cast<std::uint32_t>(id)) << 32U) |
           static_cast<std::uint32_t>(local_patch + 1);
  };
  const auto selectReference = [&](double query_x, double query_y, int row, int col,
                                   double radius) {
    ReferenceChoice choice;
    const int cells = static_cast<int>(std::ceil(radius / map.resolution));
    std::vector<ReferenceCandidate> candidates;
    for (int dr = -cells; dr <= cells; ++dr) {
      for (int dc = -cells; dc <= cells; ++dc) {
        const int rr = row + dr;
        const int cc = col + dc;
        if (!map.inBounds(rr, cc)) continue;
        const int support = map.index(rr, cc);
        const int component = road_component[static_cast<std::size_t>(support)];
        const int patch = support_patch[static_cast<std::size_t>(support)];
        const int surface_id = support_surface[static_cast<std::size_t>(support)];
        if (component < 0 || !sourceValid(patch)) {
          continue;
        }
        double support_x = 0.0;
        double support_y = 0.0;
        map.cellToWorld(rr, cc, support_x, support_y);
        const double candidate_distance = std::hypot(support_x - query_x, support_y - query_y);
        if (candidate_distance > radius) continue;
        const Plane surface = sourceModel(patch,surface_id);
        const double candidate_height = surface.height(query_x,query_y);
        if (!surface.valid ||
            !std::isfinite(candidate_height)) continue;
        auto found = std::find_if(candidates.begin(), candidates.end(),
                                  [component](const ReferenceCandidate& candidate) {
                                    return candidate.component == component;
                                  });
        if (found == candidates.end()) {
          candidates.push_back({component, patch, support, surface_id, candidate_distance});
        } else if (candidate_distance < found->distance) {
          *found = {component, patch, support, surface_id, candidate_distance};
        }
      }
    }
    if (candidates.empty()) return choice;
    choice.has_candidate = true;
    const auto best = std::min_element(candidates.begin(), candidates.end(),
                                       [](const ReferenceCandidate& left,
                                          const ReferenceCandidate& right) {
                                         return left.distance < right.distance;
                                       });
    const Plane best_plane = sourceModel(best->patch,best->surface);
    const double best_height = best_plane.height(query_x,query_y);
    const double tie_distance = std::max(map.resolution, 1e-6);
    const double cache_distance_uncertainty = std::hypot(map.resolution, map.resolution);
    for (const auto& candidate : candidates) {
      if (candidate.component == best->component) continue;
      if (candidate.distance <= best->distance + tie_distance +
                                    cache_distance_uncertainty) {
        // 格心到任意点最多相差半格对角线；近边界格按真实点位复核。
        choice.needs_point_check = true;
      }
      if (candidate.distance > best->distance + tie_distance) continue;
      const double height = sourceModel(candidate.patch,candidate.surface).height(query_x,query_y);
      if (!std::isfinite(height) || !std::isfinite(best_height) ||
          std::fabs(height - best_height) > options.ground.max_step) {
        return choice;
      }
    }
    choice.valid = std::isfinite(best_height);
    choice.patch = best->patch;
    choice.support = best->support;
    choice.surface = best->surface;
    choice.distance = best->distance;
    return choice;
  };
  const auto findReferenceGround = [&](const PointT& point, int row, int col,
                                        double& reference, double& distance) {
    const int local_patch = localPatchAt(point);
    const int id = map.index(row, col);
    const int direct_patch = support_patch[static_cast<std::size_t>(id)];
    if (local_patch >= 0 && direct_patch == local_patch &&
        std::isfinite(map.ground_z[static_cast<std::size_t>(id)])) {
      const Plane plane = sourceModel(direct_patch,support_surface[id]);
      reference = plane.height(point.x,point.y);
      distance = 0.0;
      return plane.valid && std::isfinite(reference);
    }
    const BucketKey key = referenceCacheKey(id, local_patch);
    auto cached = reference_cache.find(key);
    if (cached == reference_cache.end()) {
      double center_x = 0.0;
      double center_y = 0.0;
      map.cellToWorld(row, col, center_x, center_y);
      cached = reference_cache.emplace(
          key, selectReference(center_x, center_y, row, col,
                               options.obstacle_ground_radius + reference_padding)).first;
    }
    ReferenceChoice choice = cached->second;
    if (!choice.has_candidate) return false;
    if (!choice.valid || choice.needs_point_check) {
      // 格心恰在双道路边界时，按真实点位复核，避免缓存把一整格误判为歧义。
      choice = selectReference(point.x, point.y, row, col, options.obstacle_ground_radius);
    } else {
      double support_x = 0.0;
      double support_y = 0.0;
      const int support_row = choice.support / map.cols;
      const int support_col = choice.support % map.cols;
      map.cellToWorld(support_row, support_col, support_x, support_y);
      const double exact_distance = std::hypot(support_x - point.x, support_y - point.y);
      if (exact_distance > options.obstacle_ground_radius) {
        // 格心的扩展半径只用于缓存；真实障碍点始终严格受公开半径限制。
        choice = selectReference(point.x, point.y, row, col, options.obstacle_ground_radius);
      } else {
        choice.distance = exact_distance;
      }
    }
    if (!choice.valid || !sourceValid(choice.patch)) {
      return false;
    }
    const Plane plane = sourceModel(choice.patch,choice.surface);
    reference = plane.height(point.x,point.y);
    distance = choice.distance;
    return plane.valid && std::isfinite(reference) &&
           distance <= options.obstacle_ground_radius;
  };

  // 首遍分类结果按原点序缓存，第二遍复用以避免重复查询歧义保护参考面。
  enum class ObstacleBand : std::uint8_t { outside, residual, pending, low, body, high };
  constexpr std::uint8_t obstacleReferenceValid = 0x80U;
  struct PendingObservation {
    PointT point;
    // 必须按该格实际地面来源在点位重新求高程，不能拿格心或墙体参考代替。
    double relative = missingHeight;
  };
  std::unordered_map<int, std::vector<PendingObservation>> pending_by_cell;
  // 只记录去噪后仍存在、已由现有道路参考认定贴地、但尚无支撑的真实点。
  std::unordered_map<int, std::vector<PointT>> residual_by_cell;
  pending_by_cell.reserve(std::min<std::size_t>(count / 32U + 1U, 1048576U));
  std::vector<double> reference_distance(count,
                                         std::numeric_limits<double>::infinity());
  std::vector<std::uint8_t> obstacle_classification;
  if (ground.obstacles) obstacle_classification.reserve(ground.obstacles->size());
  for (std::size_t id = 0; id < count; ++id) {
    if (std::isfinite(map.ground_z[id])) reference_distance[id] = 0.0;
  }
  const auto classifyObstacle = [&](const PointT& point, int& id,
                                    double& reference, double& distance,
                                    bool& reference_valid) {
    reference_valid = false;
    int row = 0;
    int col = 0;
    map.worldToCell(point.x, point.y, row, col);
    if (!map.inBounds(row, col)) return ObstacleBand::outside;
    id = map.index(row, col);
    reference = missingHeight;
    distance = std::numeric_limits<double>::infinity();
    if (!findReferenceGround(point, row, col, reference, distance)) {
      return ObstacleBand::pending;
    }
    const double relative_height = point.z - reference;
    if (!std::isfinite(relative_height)) return ObstacleBand::pending;
    reference_valid = true;
    // 只有紧贴可信局部面的残差才回归地面，不构成已观测实体。
    if (std::fabs(relative_height) <= options.ground.classification_threshold) {
      return ObstacleBand::residual;
    }
    if (relative_height < 0.0) return ObstacleBand::pending;
    if (relative_height < low_height) return ObstacleBand::low;
    if (relative_height <= clearance) return ObstacleBand::body;
    return ObstacleBand::high;
  };
  const auto markPending = [&](int id, const PointT& point, bool reference_valid) {
    const std::size_t index = static_cast<std::size_t>(id);
    double relative = missingHeight;
    const int patch_id = support_patch[index];
    const int surface_id = support_surface[index];
    // 逐点参考缺失或歧义时保留无效残差，禁止格来源覆盖原分类失败。
    if (reference_valid && sourceValid(patch_id)) {
      const Plane model = sourceModel(patch_id,surface_id);
      const double ground_height = model.height(point.x,point.y);
      if (model.valid && std::isfinite(ground_height)) {
        relative = point.z - ground_height;
      }
    }
    pending_by_cell[id].push_back({point, relative});
    map.occupied[index] = 1;
    map.unclassified[index] = 1;
  };
  if (ground.obstacles) {
    for (const auto& point : ground.obstacles->points) {
      int id = -1;
      double reference = missingHeight;
      double distance = std::numeric_limits<double>::infinity();
      bool reference_valid = false;
      const ObstacleBand band = classifyObstacle(point, id, reference, distance, reference_valid);
      obstacle_classification.push_back(
          static_cast<std::uint8_t>(
              static_cast<std::uint8_t>(band) |
              (reference_valid ? obstacleReferenceValid : std::uint8_t{0})));
      if (band == ObstacleBand::outside) continue;
      if (std::isfinite(reference) &&
          distance < reference_distance[static_cast<std::size_t>(id)]) {
        map.reference_ground_z[static_cast<std::size_t>(id)] = reference;
        reference_distance[static_cast<std::size_t>(id)] = distance;
      }
      if (band == ObstacleBand::residual) {
        if (options.enable_ground_completion && !std::isfinite(map.ground_z[id])) {
          residual_by_cell[id].push_back(point);
        }
        continue;
      }
      if (band == ObstacleBand::pending) {
        markPending(id, point, reference_valid);
        continue;
      }
      map.occupied[static_cast<std::size_t>(id)] = 1;
      if (band == ObstacleBand::low) {
        add(low[static_cast<std::size_t>(id)]);
      } else if (band == ObstacleBand::body) {
        add(body[static_cast<std::size_t>(id)]);
      } else {
        add(high[static_cast<std::size_t>(id)]);
      }
    }
  }

  for (std::size_t id = 0; id < count; ++id) {
    if (low[id] >= minimum_points) map.layer_mask[id] |= layerBit(2);
    if (body[id] >= minimum_points) map.layer_mask[id] |= layerBit(1);
    if (high[id] >= minimum_points) map.layer_mask[id] |= layerBit(3);
  }

  if (ground.obstacles) {
    std::size_t obstacle_index = 0;
    for (const auto& point : ground.obstacles->points) {
      const std::uint8_t cached = obstacle_classification[obstacle_index++];
      const ObstacleBand band = static_cast<ObstacleBand>(cached & 0x07U);
      if (band == ObstacleBand::outside || band == ObstacleBand::residual ||
          band == ObstacleBand::pending) {
        continue;
      }
      int row = 0;
      int col = 0;
      map.worldToCell(point.x, point.y, row, col);
      if (!map.inBounds(row, col)) continue;
      const int id = map.index(row, col);
      const bool reference_valid = (cached & obstacleReferenceValid) != 0;
      const std::size_t index = static_cast<std::size_t>(id);
      const bool accepted =
          (band == ObstacleBand::low && low[index] >= minimum_points) ||
          (band == ObstacleBand::body && body[index] >= minimum_points) ||
          (band == ObstacleBand::high && high[index] >= minimum_points);
      if (!accepted) {
        markPending(id, point, reference_valid);
      } else {
        double& ceiling = map.ceiling_z[index];
        if (!std::isfinite(ceiling) || point.z < ceiling) ceiling = point.z;
        if (band != ObstacleBand::low) {
          double& non_low_ceiling = map.non_low_ceiling_z[index];
          if (!std::isfinite(non_low_ceiling) || point.z < non_low_ceiling) {
            non_low_ceiling = point.z;
          }
        }
        if (band == ObstacleBand::low) {
          map.low_points->push_back(point);
        } else if (band == ObstacleBand::body) {
          map.body_points->push_back(point);
        } else {
          map.high_points->push_back(point);
        }
      }
    }
  }

  for (std::size_t id = 0; id < count; ++id) {
    if (map.occupied[id] != 0) map.layer_mask[id] &= static_cast<std::uint8_t>(~layerBit(5));
    if (map.unclassified[id] != 0) map.layer_mask[id] |= layerBit(7);
  }

  if (options.enable_terrain_limits) {
    for (int row = 0; row < map.rows; ++row) {
      for (int col = 0; col < map.cols; ++col) {
        const int id = map.index(row, col);
        const double z = map.ground_z[static_cast<std::size_t>(id)];
        if (!std::isfinite(z)) continue;
        for (const auto& offset : {std::pair<int, int>{0, 1},
                                   std::pair<int, int>{1, 0}}) {
          const int rr = row + offset.first;
          const int cc = col + offset.second;
          if (!map.inBounds(rr, cc)) continue;
          const int other = map.index(rr, cc);
          const double other_z = map.ground_z[static_cast<std::size_t>(other)];
          if (std::isfinite(other_z) &&
              std::fabs(z - other_z) > options.ground.max_step) {
            map.layer_mask[static_cast<std::size_t>(id)] |= layerBit(6);
            map.layer_mask[static_cast<std::size_t>(other)] |= layerBit(6);
          }
        }
      }
    }
  }

  // 仅规范已有真实地面支撑格上的少量近地待定观测。这里不拟合新面、不改
  // ground_z/来源、不向相邻无支撑格传播；待定格先按完整连通分量审核，避免
  // 从大面积灰区中挑出少量点绕过保守判定。
  const double normalize_depth = std::min(options.ground.inlier_threshold,
                                          options.normalize_max_depth);
  const double ghost_depth = std::min({options.ground.max_step,
                                       options.ground.inlier_threshold +
                                           options.ground.classification_threshold,
                                       options.ghost_max_depth});
  struct RefinementStats {
    std::size_t candidate_components = 0, accepted_components = 0;
    std::size_t accepted_cells = 0, accepted_points = 0;
    std::size_t rejected_size = 0, rejected_support = 0, rejected_height = 0;
    std::size_t rejected_neighbours = 0, rejected_boundary = 0;
    std::size_t rejected_normal = 0, rejected_clearance = 0;
    void reject(const std::string& reason) {
      if (reason == "size") ++rejected_size;
      else if (reason == "support") ++rejected_support;
      else if (reason == "height") ++rejected_height;
      else if (reason == "neighbours") ++rejected_neighbours;
      else if (reason == "boundary") ++rejected_boundary;
      else if (reason == "normal") ++rejected_normal;
      else if (reason == "clearance") ++rejected_clearance;
    }
    std::vector<std::pair<std::string, std::size_t>> metrics() const {
      return {{"candidate_components", candidate_components},
              {"accepted_components", accepted_components},
              {"accepted_cells", accepted_cells}, {"accepted_points", accepted_points},
              {"rejected_size", rejected_size}, {"rejected_support", rejected_support},
              {"rejected_height", rejected_height}, {"rejected_neighbours", rejected_neighbours},
              {"rejected_boundary", rejected_boundary}, {"rejected_normal", rejected_normal},
              {"rejected_clearance", rejected_clearance}};
    }
  };
  RefinementStats normalization_stats, ghost_stats, completion_stats;
  std::size_t normalization_input_points = 0, ghost_input_points = 0;
  std::size_t completion_input_cells = 0;
  Clock::duration normalization_elapsed{}, ghost_elapsed{}, completion_elapsed{};
  std::int64_t classification_elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
      Clock::now() - classification_started).count();
  const std::size_t classified_supported_cells = static_cast<std::size_t>(std::count_if(
      map.ground_z.begin(), map.ground_z.end(), [](double z) { return std::isfinite(z); }));
  const std::size_t classified_pending_cells = static_cast<std::size_t>(std::count(
      map.unclassified.begin(), map.unclassified.end(), std::uint8_t{1}));
  const std::size_t classified_occupied_cells = static_cast<std::size_t>(std::count(
      map.occupied.begin(), map.occupied.end(), std::uint8_t{1}));
  std::unordered_set<int> visited_pending;
  std::unordered_set<int> normalized_cells;
  std::unordered_set<int> removed_ghost_cells;
  visited_pending.reserve(pending_by_cell.size());
  normalized_cells.reserve(pending_by_cell.size());
  removed_ghost_cells.reserve(pending_by_cell.size());
  const auto reliableRoadNeighbourCount = [&](int id, int component_id) {
    const int row = id / map.cols;
    const int col = id % map.cols;
    int reliable = 0;
    for (int dr = -1; dr <= 1; ++dr) {
      for (int dc = -1; dc <= 1; ++dc) {
        if (dr == 0 && dc == 0) continue;
        const int rr = row + dr;
        const int cc = col + dc;
        if (!map.inBounds(rr, cc)) continue;
        const std::size_t neighbour = static_cast<std::size_t>(map.index(rr, cc));
        if (map.unclassified[neighbour] != 0 || !std::isfinite(map.ground_z[neighbour]) ||
            !sourceValid(support_patch[neighbour]) || road_component[neighbour] != component_id ||
            low[neighbour] != 0 || body[neighbour] != 0 ||
            (map.layer_mask[neighbour] & layerBit(6)) != 0) {
          continue;
        }
        ++reliable;
      }
    }
    return reliable;
  };
  const auto refinement_loop_started = Clock::now();
  for (const auto& entry : pending_by_cell) {
    const int start = entry.first;
    if (visited_pending.find(start) != visited_pending.end()) continue;
    const auto shared_started = Clock::now();
    std::vector<int> component_cells;
    std::vector<int> queue{start};
    visited_pending.emplace(start);
    for (std::size_t head = 0; head < queue.size(); ++head) {
      const int current = queue[head];
      component_cells.push_back(current);
      const int row = current / map.cols;
      const int col = current % map.cols;
      for (int dr = -1; dr <= 1; ++dr) {
        for (int dc = -1; dc <= 1; ++dc) {
          if (dr == 0 && dc == 0) continue;
          const int rr = row + dr;
          const int cc = col + dc;
          if (!map.inBounds(rr, cc)) continue;
          const int next = map.index(rr, cc);
          if (pending_by_cell.find(next) == pending_by_cell.end() ||
              !visited_pending.emplace(next).second) {
            continue;
          }
          queue.push_back(next);
        }
      }
    }

    bool normalize = options.enable_ground_normalization &&
                     component_cells.size() <= static_cast<std::size_t>(options.normalize_max_cells);
    std::string normalize_rejection;
    if (options.enable_ground_normalization) {
      ++normalization_stats.candidate_components;
      if (component_cells.size() > static_cast<std::size_t>(options.normalize_max_cells)) {
        normalize_rejection = "size";
      }
    }
    std::size_t point_count = 0;
    int road_id = -1;
    for (int id : component_cells) {
      const std::size_t index = static_cast<std::size_t>(id);
      const auto observations = pending_by_cell.find(id);
      point_count += observations->second.size();
      if (!std::isfinite(map.ground_z[index]) || !sourceValid(support_patch[index]) ||
          low[index] != 0 || body[index] != 0 || road_component[index] < 0) {
        normalize = false;
        if (options.enable_ground_normalization && normalize_rejection.empty()) {
          normalize_rejection = "support";
        }
        continue;
      }
      if (road_id < 0) {
        road_id = road_component[index];
      } else if (road_id != road_component[index]) {
        normalize = false;
        if (options.enable_ground_normalization && normalize_rejection.empty()) {
          normalize_rejection = "support";
        }
      }
      if (options.enable_ground_normalization) {
        for (const auto& observation : observations->second) {
          if (!std::isfinite(observation.relative) ||
              observation.relative < -normalize_depth ||
              observation.relative >= -options.ground.classification_threshold) {
            normalize = false;
            if (normalize_rejection.empty()) normalize_rejection = "height";
            break;
          }
        }
      }
    }
    normalization_input_points += options.enable_ground_normalization ? point_count : 0;
    if (options.enable_ground_normalization && point_count >
            static_cast<std::size_t>(options.normalize_max_points) &&
        normalize_rejection.empty()) {
      normalize_rejection = "size";
    }
    if (point_count > static_cast<std::size_t>(options.normalize_max_points)) normalize = false;
    if (road_id < 0) {
      normalize = false;
      if (options.enable_ground_normalization && normalize_rejection.empty()) {
        normalize_rejection = "support";
      }
    }
    if (normalize) {
      for (int id : component_cells) {
        if (reliableRoadNeighbourCount(id, road_id) < options.normalize_min_neighbors) {
          normalize = false;
          if (normalize_rejection.empty()) normalize_rejection = "neighbours";
          break;
        }
      }
    }
    if (options.enable_ground_normalization) {
      normalization_elapsed += Clock::now() - shared_started;
      if (normalize) {
        ++normalization_stats.accepted_components;
        normalization_stats.accepted_cells += component_cells.size();
        normalization_stats.accepted_points += point_count;
      } else {
        normalization_stats.reject(normalize_rejection.empty() ? "support" : normalize_rejection);
      }
    }
    if (normalize) {
      normalized_cells.insert(component_cells.begin(), component_cells.end());
      continue;
    }
    if (!options.enable_ground_ghost_removal) continue;

    // 归一失败后才检查残影；共享的连通分量扫描只记入归一阶段，避免两阶段重复计时。
    if (!options.enable_ground_normalization) {
      ghost_elapsed += Clock::now() - shared_started;
    }
    const auto ghost_started = Clock::now();
    ghost_input_points += point_count;
    ++ghost_stats.candidate_components;
    bool remove_ghost = component_cells.size() <=
                            static_cast<std::size_t>(options.ghost_max_cells) &&
                        point_count <= static_cast<std::size_t>(options.ghost_max_points) &&
                        road_id >= 0;
    std::string ghost_rejection;
    if (component_cells.size() > static_cast<std::size_t>(options.ghost_max_cells) ||
        point_count > static_cast<std::size_t>(options.ghost_max_points)) {
      ghost_rejection = "size";
    } else if (road_id < 0) {
      ghost_rejection = "support";
    }
    int reliable_sum = 0;
    for (int id : component_cells) {
      const std::size_t index = static_cast<std::size_t>(id);
      const auto observations = pending_by_cell.find(id);
      if (!std::isfinite(map.ground_z[index]) || !sourceValid(support_patch[index]) ||
          low[index] != 0 || body[index] != 0 ||
          (map.layer_mask[index] & layerBit(6)) != 0 ||
          road_component[index] != road_id) {
        remove_ghost = false;
        if (ghost_rejection.empty()) ghost_rejection = "support";
        break;
      }
      for (const auto& observation : observations->second) {
        if (!std::isfinite(observation.relative) || observation.relative >= 0.0 ||
            -observation.relative > ghost_depth) {
          remove_ghost = false;
          if (ghost_rejection.empty()) ghost_rejection = "height";
          break;
        }
      }
      if (!remove_ghost) break;
      const int reliable = reliableRoadNeighbourCount(id, road_id);
      if (reliable < options.ghost_min_neighbors) {
        remove_ghost = false;
        if (ghost_rejection.empty()) ghost_rejection = "neighbours";
        break;
      }
      reliable_sum += reliable;
    }
    if (remove_ghost && reliable_sum < options.ghost_mean_neighbors *
                                           static_cast<int>(component_cells.size())) {
      remove_ghost = false;
      if (ghost_rejection.empty()) ghost_rejection = "neighbours";
    }
    ghost_elapsed += Clock::now() - ghost_started;
    if (remove_ghost) {
      removed_ghost_cells.insert(component_cells.begin(), component_cells.end());
      ++ghost_stats.accepted_components;
      ghost_stats.accepted_cells += component_cells.size();
      ghost_stats.accepted_points += point_count;
    } else {
      ghost_stats.reject(ghost_rejection.empty() ? "support" : ghost_rejection);
    }
  }
  if (!options.enable_ground_normalization && !options.enable_ground_ghost_removal) {
    classification_elapsed_ms += std::chrono::duration_cast<std::chrono::milliseconds>(
        Clock::now() - refinement_loop_started).count();
  }
  auto normalization_apply_started = Clock::now();
  for (int id : normalized_cells) {
    const std::size_t index = static_cast<std::size_t>(id);
    // low/body 已在审核阶段否决；高空实体可以和同XY的近地观测共存。
    map.unclassified[index] = 0;
    map.occupied[index] = high[index] != 0 ? 1 : 0;
    map.layer_mask[index] &= static_cast<std::uint8_t>(~layerBit(7));
  }
  if (options.enable_ground_normalization) {
    normalization_elapsed += Clock::now() - normalization_apply_started;
  }
  const auto ghost_apply_started = Clock::now();
  for (int id : removed_ghost_cells) {
    const std::size_t index = static_cast<std::size_t>(id);
    // 残影没有改变地面来源；高空实体仍按原有层保留占据和可视化。
    map.unclassified[index] = 0;
    map.occupied[index] = high[index] != 0 ? 1 : 0;
    map.layer_mask[index] &= static_cast<std::uint8_t>(~layerBit(7));
  }
  if (options.enable_ground_ghost_removal) {
    ghost_elapsed += Clock::now() - ghost_apply_started;
  }
  const auto classification_partition_started = Clock::now();
  for (const auto& entry : pending_by_cell) {
    const bool normalized = normalized_cells.find(entry.first) != normalized_cells.end();
    const bool removed_ghost = removed_ghost_cells.find(entry.first) !=
                               removed_ghost_cells.end();
    for (const auto& observation : entry.second) {
      if (normalized) {
        map.normalized_ground_points->push_back(observation.point);
      } else if (removed_ghost) {
        map.removed_ghost_points->push_back(observation.point);
      } else {
        map.unclassified_points->push_back(observation.point);
      }
    }
  }
  classification_elapsed_ms += std::chrono::duration_cast<std::chrono::milliseconds>(
      Clock::now() - classification_partition_started).count();

  const auto final_classification_started = Clock::now();
#ifdef _OPENMP
  const int thread_count = processingThreadCount(options.processing_threads);
#pragma omp parallel for schedule(static) num_threads(thread_count) if(thread_count > 1 && count >= 1024)
#endif
  for (std::int64_t raw_id = 0; raw_id < static_cast<std::int64_t>(count); ++raw_id) {
    const std::size_t id = static_cast<std::size_t>(raw_id);
    const std::uint8_t layers = map.layer_mask[id];
    const bool known_ground = std::isfinite(map.ground_z[id]);
    const bool pending = (layers & layerBit(7)) != 0;
    const bool trusted_ground = known_ground && !pending;
    const bool terrain = (layers & layerBit(6)) != 0;
    if (layers & layerBit(1)) {
      map.region[id] = 1;
      map.lethal[id] = 1;
      map.cost[id] = 100.0;
    } else if (layers & layerBit(2)) {
      map.region[id] = 2;
      map.lethal[id] = 1;
      map.cost[id] = 100.0;
    } else if (pending) {
      map.region[id] = 7;
      map.lethal[id] = 1;
      map.cost[id] = 100.0;
    } else if (layers & layerBit(3)) {
      map.region[id] = 3;
      map.lethal[id] = terrain || !trusted_ground;
      map.cost[id] = map.lethal[id] ? 100.0 : 15.0;
    } else if (terrain) {
      map.region[id] = 6;
      map.lethal[id] = 1;
      map.cost[id] = 100.0;
    } else if (trusted_ground) {
      map.region[id] = 0;
      map.lethal[id] = 0;
      map.cost[id] = 0.0;
    } else {
      map.region[id] = 5;
      map.lethal[id] = 1;
      map.cost[id] = 100.0;
    }
    // bit0 只表达经过验证且可通行的地面；致命、未知或地形限制不能同时伪装为自由层。
    if (map.lethal[id] != 0) map.layer_mask[id] &= static_cast<std::uint8_t>(~layerBit(0));
  }
  classification_elapsed_ms += std::chrono::duration_cast<std::chrono::milliseconds>(
      Clock::now() - final_classification_started).count();

  const auto completion_started = Clock::now();
  if (options.enable_ground_completion) {
    // 冻结原图后整块审核：8邻域外连未知、大孔、实体接触区都不补。
    // 回收真实点与纯孔洞推断共用此掩码，任何补出格都不会成为新的道路证据。
    const auto pureUnknown = [&](int id) {
      return map.region[id] == 5 && map.layer_mask[id] == layerBit(5) &&
             map.occupied[id] == 0 && map.unclassified[id] == 0 &&
             std::isnan(map.ground_z[id]) && std::isnan(map.ceiling_z[id]);
    };
    const auto reliableBoundary = [&](int id) {
      return map.region[id] == 0 && map.lethal[id] == 0 && map.occupied[id] == 0 &&
             map.unclassified[id] == 0 && std::isfinite(map.ground_z[id]) &&
             sourceValid(support_patch[id]) && road_component[id] >= 0 &&
             !std::isnan(map.ceiling_z[id]);
    };
    const auto sourcePlane = [&](int id) {
      return sourceModel(support_patch[id], support_surface[id]);
    };
    struct ProposedCompletion {
      GroundCompletion evidence;
      double ground = missingHeight,ceiling = missingHeight;
    };
    std::vector<ProposedCompletion> proposed;
    std::vector<std::uint8_t> visited(count, 0);
    for (std::size_t start = 0; start < count; ++start) {
      if (visited[start] || !pureUnknown(static_cast<int>(start))) continue;
      std::vector<int> cells{static_cast<int>(start)};
      visited[start] = 1;
      bool touches_edge = false;
      int min_row = map.rows,max_row = -1,min_col = map.cols,max_col = -1;
      for (std::size_t head = 0; head < cells.size(); ++head) {
        const int row = cells[head] / map.cols,col = cells[head] % map.cols;
        min_row = std::min(min_row,row);max_row = std::max(max_row,row);
        min_col = std::min(min_col,col);max_col = std::max(max_col,col);
        if (row == 0 || col == 0 || row + 1 == map.rows || col + 1 == map.cols) touches_edge = true;
        for (int dr = -1; dr <= 1; ++dr) for (int dc = -1; dc <= 1; ++dc) {
          const int rr = row + dr,cc = col + dc;
          if (!map.inBounds(rr,cc)) continue;
          const int next = map.index(rr,cc);
          if (visited[next] || !pureUnknown(next)) continue;
          visited[next] = 1;
          cells.push_back(next);
        }
      }
      ++completion_stats.candidate_components;
      completion_input_cells += cells.size();
      if (touches_edge) {
        completion_stats.reject("boundary");
        continue;
      }
      if (cells.size() > static_cast<std::size_t>(options.completion_max_cells) ||
          (max_row - min_row + 1) * map.resolution > options.completion_max_span + 1e-9 ||
          (max_col - min_col + 1) * map.resolution > options.completion_max_span + 1e-9) {
        completion_stats.reject("size");
        continue;
      }
      std::vector<int> boundary;
      bool valid = true;
      std::string rejection;
      int component = -1;
      double ceiling = std::numeric_limits<double>::infinity();
      for (int id : cells) {
        const int row = id / map.cols,col = id % map.cols;
        for (int dr = -1; dr <= 1; ++dr) for (int dc = -1; dc <= 1; ++dc) {
          const int other = map.index(row + dr,col + dc);
          if (std::find(cells.begin(),cells.end(),other) != cells.end()) continue;
          if (!reliableBoundary(other) ||
              (component >= 0 && road_component[other] != component)) {
            valid = false;
            if (rejection.empty()) rejection = "boundary";
            continue;
          }
          component = road_component[other];
          ceiling = std::min(ceiling,map.ceiling_z[other]);
          if (std::find(boundary.begin(),boundary.end(),other) == boundary.end()) boundary.push_back(other);
        }
      }
      if (!valid || boundary.empty()) {
        completion_stats.reject(rejection.empty() ? "boundary" : rejection);
        continue;
      }
      for (int first : boundary) for (int second : boundary) {
        if (!sourcePlane(first).valid ||
            planeNormalDot(sourcePlane(first),sourcePlane(second)) < options.ground.min_normal_z) {
          valid = false;
          if (rejection.empty()) rejection = "normal";
        }
      }
      if (!valid) {
        completion_stats.reject(rejection.empty() ? "normal" : rejection);
        continue;
      }
      // 所有局部面在同一XY位置投影后才比较残差，坡面自身的高程变化不会被当作台阶。
      const auto predict = [&](double x,double y,double& height,double& error,double& distance) {
        double weighted = 0.0,weights = 0.0;
        distance = 0.0;
        for (int source : boundary) {
          double sx = 0.0,sy = 0.0;
          map.cellToWorld(source / map.cols,source % map.cols,sx,sy);
          const double d = std::hypot(x - sx,y - sy);
          const double weight = 1.0 / std::max(d * d,map.resolution * map.resolution * 0.25);
          const double prediction = sourcePlane(source).height(x,y);
          if (!std::isfinite(prediction)) return false;
          weighted += weight * prediction;weights += weight;
          distance = std::max(distance,d);
        }
        height = weighted / weights;
        error = 0.0;
        for (int source : boundary) error = std::max(error,std::fabs(sourcePlane(source).height(x,y) - height));
        return std::isfinite(height) && error <= options.ground.classification_threshold;
      };
      struct RecoveredPoint { PointT point; int patch,surface; };
      std::vector<RecoveredPoint> recovered;
      for (int id : cells) {
        const auto found = residual_by_cell.find(id);
        if (found == residual_by_cell.end()) continue;
        for (const auto& point : found->second) {
          double prediction = 0.0,error = 0.0,distance = 0.0;
          if (!predict(point.x,point.y,prediction,error,distance)) {
            valid = false;
            if (rejection.empty()) rejection = "height";
            break;
          }
          bool matches = true;
          for (int source : boundary) {
            if (std::fabs(point.z - sourcePlane(source).height(point.x,point.y)) >
                options.ground.classification_threshold) matches = false;
          }
          if (!matches) {
            valid = false;
            if (rejection.empty()) rejection = "height";
            break;
          }
          // 沿用现有参考选择的道路冲突判定，且来源必须真的位于已审核的孔洞边界。
          const auto choice = selectReference(point.x,point.y,id / map.cols,id % map.cols,
                                               options.obstacle_ground_radius);
          if (!choice.valid || std::find(boundary.begin(),boundary.end(),choice.support) == boundary.end() ||
              road_component[choice.support] != component) {
            valid = false;
            if (rejection.empty()) rejection = "support";
            break;
          }
          recovered.push_back({point,choice.patch,choice.surface});
        }
        if (!valid) break;
      }
      if (!valid) {
        completion_stats.reject(rejection.empty() ? "support" : rejection);
        continue;
      }
      std::vector<ProposedCompletion> local;
      for (int id : cells) {
        double x = 0.0,y = 0.0;
        map.cellToWorld(id / map.cols,id % map.cols,x,y);
        ProposedCompletion candidate;
        auto& evidence = candidate.evidence;
        evidence.index = id;evidence.kind = 2;evidence.source_cells = boundary;
        if (!predict(x,y,candidate.ground,evidence.max_prediction_error,evidence.max_support_distance)) {
          valid = false;
          if (rejection.empty()) rejection = "height";
          break;
        }
        const RecoveredPoint* nearest = nullptr;
        double nearest_distance = std::numeric_limits<double>::infinity();
        for (const auto& point : recovered) {
          const double d = std::hypot(x - point.point.x,y - point.point.y);
          bool same_cell = false;
          if (options.ground.support_radius == 0.0) {
            int point_row=0,point_col=0;
            map.worldToCell(point.point.x,point.point.y,point_row,point_col);
            same_cell = map.inBounds(point_row,point_col) && map.index(point_row,point_col)==id;
          }
          if ((same_cell || d <= options.ground.support_radius) && d < nearest_distance) {
            nearest = &point;nearest_distance = d;
          }
        }
        if (nearest) {
          const double height = sourceModel(nearest->patch,nearest->surface).height(x,y);
          double error = 0.0;
          for (int source : boundary) error = std::max(error,std::fabs(sourcePlane(source).height(x,y) - height));
          if (std::isfinite(height) && error <= options.ground.classification_threshold) {
            candidate.ground = height;evidence.kind = 1;
            evidence.observed_point = {nearest->point.x,nearest->point.y,nearest->point.z};
            evidence.source_patch = external ? -1 : nearest->patch;
            evidence.source_model_cell = external ? nearest->patch : -1;
            evidence.source_surface = nearest->surface;
            evidence.max_prediction_error = error;evidence.max_support_distance = nearest_distance;
          }
        }
        // 有保留实测点的格必须由该观测恢复，不能在点不一致时退成“无点孔洞”。
        if (residual_by_cell.find(id) != residual_by_cell.end() && evidence.kind != 1) {
          valid = false;
          if (rejection.empty()) rejection = "support";
          break;
        }
        candidate.ceiling = ceiling;
        if (std::isnan(ceiling) || ceiling < candidate.ground + options.vehicle.lethalHeight()) {
          valid = false;
          if (rejection.empty()) rejection = "clearance";
          break;
        }
        local.push_back(std::move(candidate));
      }
      if (valid) {
        ++completion_stats.accepted_components;
        completion_stats.accepted_cells += local.size();
        completion_stats.accepted_points += recovered.size();
        proposed.insert(proposed.end(),local.begin(),local.end());
      } else {
        completion_stats.reject(rejection.empty() ? "support" : rejection);
      }
    }
    for (const auto& candidate : proposed) {
      const auto& evidence = candidate.evidence;
      const int id = evidence.index;
      map.ground_z[id] = candidate.ground;map.ceiling_z[id] = candidate.ceiling;
      map.non_low_ceiling_z[id] = candidate.ceiling;
      map.ground_patch[id] = evidence.source_patch;map.ground_surface[id] = evidence.source_surface;
      map.ground_model_cell[id] = evidence.source_model_cell;
      map.ground_evidence[id] = evidence.kind == 1 ? 2 : 3;
      map.region[id] = 0;map.lethal[id] = 0;map.cost[id] = 0.0;map.layer_mask[id] = layerBit(0);
      map.ground_completions.push_back(evidence);
    }
    completion_elapsed = Clock::now() - completion_started;
  }
  map.base_region = map.region;
  const auto appendRefinementStage = [&](const std::string& stage, Clock::duration elapsed,
      bool skipped, std::size_t input_count, const std::string& input_kind,
      std::size_t output_count, const std::string& output_kind,
      std::vector<std::pair<std::string, std::size_t>> metrics) {
    PipelineStageRecord record;
    record.stage = stage;
    record.elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(elapsed).count();
    record.skipped = skipped;
    record.input_count = input_count;
    record.input_kind = input_kind;
    record.output_count = output_count;
    record.output_kind = output_kind;
    record.metrics = std::move(metrics);
    map.refinement_stages.push_back(std::move(record));
  };
  PipelineStageRecord classification;
  classification.stage = "classification";
  classification.elapsed_ms = classification_elapsed_ms;
  classification.input_count = classification_input_points;
  classification.input_kind = "points";
  classification.output_count = count;
  classification.output_kind = "cells";
  classification.metrics = {{"supported_cells", classified_supported_cells},
                            {"pending_cells", classified_pending_cells},
                            {"occupied_cells", classified_occupied_cells}};
  map.refinement_stages.push_back(std::move(classification));
  appendRefinementStage("normalization", normalization_elapsed,
      !options.enable_ground_normalization, normalization_input_points, "points",
      normalization_stats.accepted_points, "points", normalization_stats.metrics());
  appendRefinementStage("ghost_removal", ghost_elapsed,
      !options.enable_ground_ghost_removal, ghost_input_points, "points",
      ghost_stats.accepted_points, "points", ghost_stats.metrics());
  auto completion_metrics = completion_stats.metrics();
  const std::size_t recovered_cells = static_cast<std::size_t>(std::count_if(
      map.ground_completions.begin(), map.ground_completions.end(),
      [](const GroundCompletion& record) { return record.kind == 1; }));
  completion_metrics.emplace_back("recovered_cells", recovered_cells);
  completion_metrics.emplace_back("inferred_cells", map.ground_completions.size() - recovered_cells);
  appendRefinementStage("completion", completion_elapsed,
      !options.enable_ground_completion, completion_input_cells, "cells",
      completion_stats.accepted_cells, "cells", std::move(completion_metrics));
  if (!options.enable_inflation) return map;
  inflateCostmap(map, options);
  return map;
}
Costmap buildLocalCostmap(const CloudPtr& cloud, const GroundResult& ground,
                         const PipelineOptions& options) {
  return CostmapAdapter::convert(cloud, ground, options);
}
}
