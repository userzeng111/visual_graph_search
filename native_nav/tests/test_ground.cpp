#include "pcdnav/algorithms/costmap.hpp"
#include "pcdnav/algorithms/ground.hpp"
#include "pcdnav/algorithms/point_cloud.hpp"
#include "pcdnav/controllers/point_cloud_pipeline.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <stdexcept>
#include <string>
#include <utility>

namespace {

using namespace pcdnav;

void require(bool condition, const std::string& message) {
  if (!condition) throw std::runtime_error(message);
}

CloudPtr makeCloud() { return CloudPtr(new CloudT()); }

std::uint8_t layerBit(std::uint8_t region) {
  return static_cast<std::uint8_t>(std::uint8_t{1} << region);
}

void addPoint(const CloudPtr& points, double x, double y, double z) {
  PointT point;
  point.x = static_cast<float>(x);
  point.y = static_cast<float>(y);
  point.z = static_cast<float>(z);
  points->push_back(point);
}

void addSurface(const CloudPtr& points, double x0, double x1, double y0,
                double y1, double step, double a, double b, double c) {
  for (double x = x0; x <= x1 + 1e-9; x += step) {
    for (double y = y0; y <= y1 + 1e-9; y += step) {
      addPoint(points, x, y, a * x + b * y + c);
    }
  }
}

PipelineOptions testOptions() {
  PipelineOptions options;
  options.resolution = 0.2;
  options.ground.voxel_xy = 1.0;
  options.ground.low_percentile = 30.0;
  options.ground.inlier_threshold = 0.05;
  options.ground.classification_threshold = 0.03;
  options.ground.max_rms = 0.03;
  options.ground.support_radius = 0.31;
  options.ground.max_step = 0.15;
  options.ground.min_inliers = 6;
  options.ground.min_inlier_ratio = 0.5;
  options.ground.min_coverage_ratio = 0.2;
  options.ground.cluster_tolerance = 0.25;
  options.vehicle.length = 0.2;
  options.vehicle.width = 0.2;
  options.vehicle.safety_margin = 0.0;
  return options;
}

GroundResult onePlaneGround(double size = 2.0, double a = 0.0, double b = 0.0,
                            double c = 0.0) {
  GroundResult ground;
  LocalPlane patch;
  patch.x = 0.0;
  patch.y = 0.0;
  patch.size = size;
  patch.plane.a = a;
  patch.plane.b = b;
  patch.plane.c = c;
  patch.plane.valid = true;
  ground.patches.push_back(patch);
  return ground;
}

GroundResult supportedFlatGround(const CloudPtr& cloud, double patch_size = 2.0) {
  GroundResult ground = onePlaneGround(patch_size);
  for (double x = 0.0; x <= 2.0 + 1e-9; x += 0.2) {
    for (double y = 0.0; y <= 2.0 + 1e-9; y += 0.2) {
      addPoint(cloud, x, y, 0.0);
      addPoint(ground.ground, x, y, 0.0);
    }
  }
  return ground;
}

void addObstacleObservation(const CloudPtr& cloud, GroundResult& ground,
                            double x, double y, double z) {
  addPoint(cloud, x, y, z);
  addPoint(ground.obstacles, x, y, z);
}

LocalPlane manualSurfacePatch(double x, double y, double coarse_z, double local_z) {
  LocalPlane patch;
  patch.x = x;
  patch.y = y;
  patch.size = 1.0;
  patch.plane.c = coarse_z;
  patch.plane.valid = true;
  patch.surface_resolution = 0.5;
  patch.surface_cols = 2;
  patch.surface_rows = 2;
  Plane local;
  local.c = local_z;
  local.valid = true;
  patch.local_surfaces.assign(4, LocalSurface{local, 12});
  return patch;
}

void testDefaultPipelineSafetyOptions() {
  const PipelineOptions options;
  require(options.voxel_size == 0.0, "默认仍启用了体素降采样");
  require(options.enable_noise_filter && options.ground.enable_surface_growth &&
              options.enable_ground_normalization && options.enable_ground_ghost_removal,
          "新增前处理和近地后处理开关默认值改变");
  require(!options.enable_terrain_limits, "默认仍启用了地形超限筛查");
  require(std::fabs(options.obstacle_ground_radius - 3.0) < 1e-9,
          "障碍局部参考半径默认值错误");
}

void testFlatGround() {
  auto points = makeCloud();
  addSurface(points, 0.0, 2.0, 0.0, 2.0, 0.1, 0.0, 0.0, 0.0);
  const auto options = testOptions();
  const GroundResult ground = fitLocalGround(points, options.ground);
  const Costmap map = buildLocalCostmap(points, ground, options);
  require(!ground.ground->empty(), "纯平面未被识别为地面");
  require(std::isfinite(map.groundAt(1.0, 1.0)), "纯平面缺少地面高度；地面点="+
              std::to_string(ground.ground->size())+"，局部块="+
              std::to_string(ground.patches.size())+"，目标高度="+
              std::to_string(map.groundAt(1.0, 1.0)));
  int row = 0;
  int col = 0;
  map.worldToCell(1.0, 1.0, row, col);
  require(map.isFree(row, col, false), "纯平面被误判为障碍");
  require(std::isinf(map.ceiling_z[static_cast<std::size_t>(map.index(row, col))]),
          "开阔地面未写入无顶障标记");
  require(map.base_region.size() == map.region.size(), "缺少独立基础类别");
  for (size_t i = 0; i < map.region.size(); ++i) {
    require(map.region[i] != 4 && map.inflated[i] == 0,
            "默认模式不应计算膨胀层");
  }
}

void testIsolatedNoiseFilter() {
  auto points = makeCloud();
  addSurface(points, 0.0, 0.2, 0.0, 0.2, 0.1, 0.0, 0.0, 0.0);
  addPoint(points, 8.0, 8.0, 3.0);
  CloudPtr rejected;
  const CloudPtr filtered = removeIsolatedPoints(points, 0.25, 3, rejected);
  require(filtered->size() == 9, "半径去噪未保留连续地面点");
  require(rejected && rejected->size() == 1, "半径去噪未导出孤立飞点");
  require(std::fabs(rejected->points[0].x - 8.0F) < 1e-6F,
          "导出的剔除点不是孤立飞点");
}

void testSharedPreprocessingStagesAndNoiseSwitch() {
  auto points = makeCloud();
  addSurface(points, 0.0, 0.2, 0.0, 0.2, 0.1, 0.0, 0.0, 0.0);
  addPoint(points, 8.0, 8.0, 3.0);
  PipelineOptions options;
  options.noise_radius = 0.25;
  options.noise_min_neighbors = 3;
  std::vector<PipelineStageRecord> records;
  const auto prepared = preparePointCloud(points, options, {},
      [&](const PipelineStageRecord& record) { records.push_back(record); });
  require(prepared.raw->size() == points->size() && prepared.voxel->size() == points->size() &&
              prepared.filtered->size() == 9 && prepared.rejected->size() == 1,
          "共用预处理阶段未保留原始、降采样和去噪结果");
  require(records.size() == 3 && records[0].stage == "roi" && records[0].skipped &&
              records[1].stage == "voxel" && records[1].skipped &&
              records[2].stage == "noise" && !records[2].skipped &&
              records[2].input_count == points->size() && records[2].output_count == 9,
          "预处理阶段事件没有稳定记录实际跳过状态和点数");

  options.enable_noise_filter = false;
  records.clear();
  // PointXYZ以float保存，标称0.2可能略大于double边界0.2；给ROI留出容差，
  // 让用例只验证裁切与去噪开关，不把浮点边界误差当成ROI功能要求。
  const auto unfiltered = preparePointCloud(points, options, {0.0, 0.0, 0.25, 0.25},
      [&](const PipelineStageRecord& record) { records.push_back(record); });
  require(unfiltered.raw->size() == 9 && unfiltered.voxel->size() == 9 &&
              unfiltered.filtered->size() == 9 && unfiltered.rejected->empty(),
          "关闭去噪或ROI后，三后端共用输入阶段不正确");
  require(records.size() == 3 && !records[0].skipped && records[0].input_count == 10 &&
              records[0].output_count == 9 && records[2].skipped,
          "ROI和关闭去噪没有在阶段事件中体现");
}

void testLowObstacleIsNotGround() {
  auto points = makeCloud();
  addSurface(points, 0.0, 2.0, 0.0, 2.0, 0.1, 0.0, 0.0, 0.0);
  addPoint(points, 1.0, 1.0, 0.04);
  const auto options = testOptions();
  const GroundResult ground = fitLocalGround(points, options.ground);
  const Costmap map = buildLocalCostmap(points, ground, options);
  int row = 0;
  int col = 0;
  map.worldToCell(1.0, 1.0, row, col);
  require(map.region[static_cast<std::size_t>(map.index(row, col))] == 2,
          "高于分类阈值的低障被平面拟合容差吞掉");
  const auto id = static_cast<std::size_t>(map.index(row, col));
  require(std::isfinite(map.ceiling_z[id]) &&
              std::isinf(map.non_low_ceiling_z[id]) && map.non_low_ceiling_z[id] > 0,
          "低障原始高度必须保留，条件通行净空应排除已分类低障");
}

void testObstacleUsesNeighbourPlaneWithoutMakingGroundFree() {
  auto cloud = makeCloud();
  addPoint(cloud, 0.0, 0.0, 0.0);
  addPoint(cloud, 0.5, 1.0, 0.0);
  addPoint(cloud, 1.0, 1.0, 0.5);
  addPoint(cloud, 1.8, 1.8, 0.0);
  GroundResult ground = onePlaneGround();
  addPoint(ground.ground, 0.5, 1.0, 0.0);
  addPoint(ground.obstacles, 1.0, 1.0, 0.5);
  auto options = testOptions();
  options.ground.voxel_xy = 2.0;
  options.obstacle_ground_radius = 1.0;
  const Costmap map = buildLocalCostmap(cloud, ground, options);
  int row = 0;
  int col = 0;
  map.worldToCell(1.0, 1.0, row, col);
  const std::size_t id = static_cast<std::size_t>(map.index(row, col));
  require(!std::isfinite(map.ground_z[id]), "邻近平面参考错误地写成了通行地面");
  require(std::isfinite(map.reference_ground_z[id]), "邻近平面未用于障碍相对高度分类");
  require(map.occupied[id] != 0 && (map.layer_mask[id] & layerBit(1)) != 0 &&
              (map.layer_mask[id] & layerBit(5)) == 0 &&
              (map.layer_mask[id] & layerBit(7)) == 0,
          "有可靠局部参考的墙体未保留为已分类实体");
  require(map.region[id] == 1 && map.isLethal(row, col),
          "无同格地面的墙体没有保守投影为致命障碍");
}

void testObstacleWithoutReferenceStaysUnclassified() {
  auto cloud = makeCloud();
  addPoint(cloud, 1.0, 1.0, 0.5);
  GroundResult ground = onePlaneGround();
  addPoint(ground.obstacles, 1.0, 1.0, 0.5);
  auto options = testOptions();
  options.ground.voxel_xy = 2.0;
  const Costmap map = buildLocalCostmap(cloud, ground, options);
  int row = 0;
  int col = 0;
  map.worldToCell(1.0, 1.0, row, col);
  const std::size_t id = static_cast<std::size_t>(map.index(row, col));
  require(map.unclassified_points->size() == 1 && map.unclassified[id] != 0 &&
              map.occupied[id] != 0,
          "无可用局部参考的墙体没有保留诊断点");
  require((map.layer_mask[id] & layerBit(7)) != 0 &&
              (map.layer_mask[id] & layerBit(5)) == 0 && map.region[id] == 7,
          "无参考障碍没有保持已占据高度待定语义");
  require(!map.isFree(row, col, false), "无参考障碍被错误放行");
}

void testDirectReferenceUsesPointHeight() {
  auto cloud = makeCloud();
  addPoint(cloud, 0.0, 0.0, 0.0);
  addPoint(cloud, 2.0, 2.0, 0.6);
  addPoint(cloud, 1.02, 1.0, 0.306);
  addPoint(cloud, 1.02, 1.0, 0.346);
  GroundResult ground = onePlaneGround(2.0, 0.3);
  addPoint(ground.ground, 1.02, 1.0, 0.306);
  addPoint(ground.obstacles, 1.02, 1.0, 0.346);
  auto options = testOptions();
  options.ground.voxel_xy = 2.0;
  const Costmap map = buildLocalCostmap(cloud, ground, options);
  int row = 0;
  int col = 0;
  map.worldToCell(1.02, 1.0, row, col);
  const std::size_t id = static_cast<std::size_t>(map.index(row, col));
  require((map.layer_mask[id] & layerBit(2)) != 0,
          "同格坡面障碍没有按点位局部平面高度分类");
}

void testNegativeRelativePointStaysUnknown() {
  auto cloud = makeCloud();
  addPoint(cloud, 0.0, 0.0, 0.0);
  addPoint(cloud, 1.0, 1.0, 0.0);
  addPoint(cloud, 1.0, 1.0, -0.2);
  GroundResult ground = onePlaneGround();
  addPoint(ground.ground, 1.0, 1.0, 0.0);
  addPoint(ground.obstacles, 1.0, 1.0, -0.2);
  auto options = testOptions();
  options.ground.voxel_xy = 2.0;
  const Costmap map = buildLocalCostmap(cloud, ground, options);
  int row = 0;
  int col = 0;
  map.worldToCell(1.0, 1.0, row, col);
  const std::size_t id = static_cast<std::size_t>(map.index(row, col));
  require(map.unclassified_points->size() == 1 && map.removed_ghost_points->empty() &&
              map.unclassified[id] != 0 &&
              map.occupied[id] != 0 && (map.layer_mask[id] & layerBit(7)) != 0 &&
              (map.layer_mask[id] & layerBit(5)) == 0,
          "明显低于参考面的非地面点被静默丢弃");
  require(map.region[id] == 7 && map.lethal[id] != 0 &&
              (map.layer_mask[id] & layerBit(0)) == 0,
          "负相对高度诊断格被错误保留为自由地面");
}

void testDefaultNearGroundGhostIsRemovedWithoutChangingGround() {
  auto cloud = makeCloud();
  GroundResult ground = supportedFlatGround(cloud, 6.0);
  addObstacleObservation(cloud, ground, 1.05, 1.05, -0.14);
  const PipelineOptions options;
  const Costmap map = buildLocalCostmap(cloud, ground, options);
  const auto& point = ground.obstacles->points.front();
  int row = 0;
  int col = 0;
  map.worldToCell(point.x, point.y, row, col);
  const std::size_t id = static_cast<std::size_t>(map.index(row, col));
  require(map.removed_ghost_points->size() == 1 && map.normalized_ground_points->empty() &&
              map.unclassified_points->empty() && map.unclassified[id] == 0 &&
              map.occupied[id] == 0 && map.region[id] == 0 && map.isFree(row, col, false) &&
              std::isfinite(map.ground_z[id]) && map.ground_patch[id] == 0 &&
              std::fabs(map.removed_ghost_points->points.front().z - point.z) < 1e-6F,
          "默认-14厘米单点残影没有按原始XYZ剔除或意外改变地面来源");
}

void testGhostAllowsFourVotesAndKeepsHighLayer() {
  auto cloud = makeCloud();
  // 固定地图原点，使下列点正好位于20厘米栅格中心；只提供必要地面源，构造
  // 两个对角待定格的可靠票分别为4和6，平均票为5。
  addPoint(cloud, 0.0, 0.0, 0.0);
  addPoint(cloud, 2.0, 2.0, 0.0);
  GroundResult ground = onePlaneGround(6.0);
  const std::array<std::pair<double, double>, 10> sources{{
      {1.1, 1.1}, {1.3, 1.3}, {0.9, 0.9}, {0.9, 1.1}, {1.1, 1.3},
      {1.3, 1.1}, {1.5, 1.1}, {1.5, 1.3}, {1.1, 1.5}, {1.3, 1.5}}};
  for (const auto& source : sources) {
    addPoint(cloud, source.first, source.second, 0.0);
    addPoint(ground.ground, source.first, source.second, 0.0);
  }
  addObstacleObservation(cloud, ground, 1.1, 1.1, -0.14);
  addObstacleObservation(cloud, ground, 1.3, 1.3, -0.14);
  addObstacleObservation(cloud, ground, 1.1, 1.1, 2.2);
  PipelineOptions options;
  options.ground.support_radius = 0.06;
  const Costmap map = buildLocalCostmap(cloud, ground, options);
  int first_row = 0;
  int first_col = 0;
  int second_row = 0;
  int second_col = 0;
  map.worldToCell(ground.obstacles->points[0].x, ground.obstacles->points[0].y,
                  first_row, first_col);
  map.worldToCell(ground.obstacles->points[1].x, ground.obstacles->points[1].y,
                  second_row, second_col);
  const std::size_t first = static_cast<std::size_t>(map.index(first_row, first_col));
  const std::size_t second = static_cast<std::size_t>(map.index(second_row, second_col));
  require(map.removed_ghost_points->size() == 2 && map.unclassified_points->empty() &&
              map.high_points->size() == 1 && map.unclassified[first] == 0 &&
              map.unclassified[second] == 0 && map.occupied[first] != 0 &&
              (map.layer_mask[first] & layerBit(3)) != 0 &&
              (map.layer_mask[first] & layerBit(7)) == 0 && map.region[first] == 3 &&
              map.isFree(first_row, first_col, false) && map.isFree(second_row, second_col, false),
          "4票小残影分量未剔除，或高空层没有与剔除结果并存");
}

void testSmallNearGroundPendingIsNormalized() {
  auto cloud = makeCloud();
  GroundResult ground = supportedFlatGround(cloud, 6.0);
  for (int i = 0; i < 3; ++i) addObstacleObservation(cloud, ground, 1.05, 1.05, -0.08);
  PipelineOptions options;
  const Costmap map = buildLocalCostmap(cloud, ground, options);
  int row = 0;
  int col = 0;
  const auto& normalized_point = ground.obstacles->points.front();
  map.worldToCell(normalized_point.x, normalized_point.y, row, col);
  const std::size_t id = static_cast<std::size_t>(map.index(row, col));
  require(map.normalized_ground_points->size() == 3 && map.unclassified_points->empty() &&
              map.unclassified[id] == 0 && map.occupied[id] == 0 && map.region[id] == 0 &&
              map.lethal[id] == 0 && std::isfinite(map.ground_z[id]) &&
              map.ground_patch[id] == 0,
          "默认6至12厘米范围内的小型近地待定簇没有恢复为已有地面支撑上的自由格");
}

void testSmallNearGroundPendingNeedsSupportAndSizeLimit() {
  auto unsupported_cloud = makeCloud();
  GroundResult unsupported = onePlaneGround();
  for (int i = 0; i < 3; ++i) {
    addObstacleObservation(unsupported_cloud, unsupported, 1.05, 1.05, -0.04);
  }
  auto options = testOptions();
  options.ground.voxel_xy = 2.0;
  const Costmap unsupported_map = buildLocalCostmap(unsupported_cloud, unsupported, options);
  int row = 0;
  int col = 0;
  const auto& unsupported_point = unsupported.obstacles->points.front();
  unsupported_map.worldToCell(unsupported_point.x, unsupported_point.y, row, col);
  const std::size_t unsupported_id =
      static_cast<std::size_t>(unsupported_map.index(row, col));
  require(unsupported_map.normalized_ground_points->empty() &&
              unsupported_map.unclassified_points->size() == 3 &&
              unsupported_map.region[unsupported_id] == 7 &&
              !std::isfinite(unsupported_map.ground_z[unsupported_id]),
          "无实际地面支撑的小型灰簇被错误放行：normalized="+
              std::to_string(unsupported_map.normalized_ground_points->size())+
              "，unclassified="+std::to_string(unsupported_map.unclassified_points->size())+
              "，region="+std::to_string(unsupported_map.region[unsupported_id])+
              "，ground="+std::to_string(unsupported_map.ground_z[unsupported_id]));

  auto cloud = makeCloud();
  GroundResult ground = supportedFlatGround(cloud);
  for (int i = 0; i < 13; ++i) addObstacleObservation(cloud, ground, 1.05, 1.05, -0.04);
  const Costmap large_map = buildLocalCostmap(cloud, ground, options);
  const auto& large_point = ground.obstacles->points.front();
  large_map.worldToCell(large_point.x, large_point.y, row, col);
  const std::size_t large_id = static_cast<std::size_t>(large_map.index(row, col));
  require(large_map.normalized_ground_points->empty() &&
              large_map.unclassified_points->size() == 13 && large_map.region[large_id] == 7,
          "超过12点的待定灰簇被错误选取为近地面");
}

void testNearGroundNormalizationKeepsLowAndHighEntities() {
  auto cloud = makeCloud();
  GroundResult low_ground = supportedFlatGround(cloud);
  for (int i = 0; i < 3; ++i) addObstacleObservation(cloud, low_ground, 1.05, 1.05, -0.04);
  addObstacleObservation(cloud, low_ground, 1.05, 1.05, 0.04);
  auto options = testOptions();
  options.ground.voxel_xy = 2.0;
  const Costmap low_map = buildLocalCostmap(cloud, low_ground, options);
  int row = 0;
  int col = 0;
  const auto& low_point = low_ground.obstacles->points.front();
  low_map.worldToCell(low_point.x, low_point.y, row, col);
  const std::size_t low_id = static_cast<std::size_t>(low_map.index(row, col));
  require(low_map.normalized_ground_points->empty() && low_map.unclassified_points->size() == 3 &&
              (low_map.layer_mask[low_id] & layerBit(2)) != 0 &&
              low_map.region[low_id] == 2 && low_map.lethal[low_id] != 0,
          "同格低障被近地待定规范错误吞掉");

  auto high_cloud = makeCloud();
  GroundResult high_ground = supportedFlatGround(high_cloud);
  for (int i = 0; i < 3; ++i) {
    addObstacleObservation(high_cloud, high_ground, 1.05, 1.05, -0.04);
  }
  addObstacleObservation(high_cloud, high_ground, 1.05, 1.05, 2.2);
  const Costmap high_map = buildLocalCostmap(high_cloud, high_ground, options);
  const auto& high_point = high_ground.obstacles->points.front();
  high_map.worldToCell(high_point.x, high_point.y, row, col);
  const std::size_t high_id = static_cast<std::size_t>(high_map.index(row, col));
  require(high_map.normalized_ground_points->size() == 3 && high_map.unclassified_points->empty() &&
              high_map.high_points->size() == 1 &&
              (high_map.layer_mask[high_id] & layerBit(3)) != 0 &&
              (high_map.layer_mask[high_id] & layerBit(7)) == 0 &&
              high_map.region[high_id] == 3 && high_map.isFree(row, col, false),
          "高空实体没有与同XY规范近地观测正确共存");
}

void testLargePendingComponentCannotBePartiallyNormalized() {
  auto cloud = makeCloud();
  GroundResult ground = supportedFlatGround(cloud);
  const std::array<double, 5> xs{0.65, 0.85, 1.05, 1.25, 1.45};
  for (std::size_t i = 0; i < xs.size(); ++i) {
    // 最后一个点既使组件超过四格，也明显超出近地深度；整片必须共同拒绝，
    // 不能从前四格切出一个看似合格的小分量。
    addObstacleObservation(cloud, ground, xs[i], 1.05, i + 1 == xs.size() ? -0.20 : -0.04);
  }
  auto options = testOptions();
  options.ground.voxel_xy = 2.0;
  const Costmap map = buildLocalCostmap(cloud, ground, options);
  require(map.normalized_ground_points->empty() && map.unclassified_points->size() == xs.size(),
          "大待定连通分量被拆分后局部规范为地面");
  for (std::size_t i = 0; i < xs.size(); ++i) {
    int row = 0;
    int col = 0;
    const auto& point = ground.obstacles->points[i];
    map.worldToCell(point.x, point.y, row, col);
    const std::size_t id = static_cast<std::size_t>(map.index(row, col));
    require(map.region[id] == 7 && map.lethal[id] != 0,
            "含异常深度的大待定连通分量存在被放行的子格");
  }
}

void testPureUnknownIsNotOccupied() {
  auto cloud = makeCloud();
  addPoint(cloud, 1.0, 1.0, 0.0);
  const GroundResult ground;
  const Costmap map = buildLocalCostmap(cloud, ground, testOptions());
  int row = 0;
  int col = 0;
  map.worldToCell(1.0, 1.0, row, col);
  const std::size_t id = static_cast<std::size_t>(map.index(row, col));
  require(map.occupied[id] == 0 && map.unclassified[id] == 0 &&
              (map.layer_mask[id] & layerBit(5)) != 0 &&
              (map.layer_mask[id] & layerBit(7)) == 0 && map.region[id] == 5,
          "空的未知空间被错误标记为已观测实体");
}

void testHighEntityKeepsReliableGroundTraversable() {
  auto cloud = makeCloud();
  addPoint(cloud, 0.0, 0.0, 0.0);
  addPoint(cloud, 2.0, 2.0, 0.0);
  addPoint(cloud, 1.0, 1.0, 0.0);
  addPoint(cloud, 1.0, 1.0, 2.2);
  GroundResult ground = onePlaneGround();
  addPoint(ground.ground, 1.0, 1.0, 0.0);
  addPoint(ground.obstacles, 1.0, 1.0, 2.2);
  auto options = testOptions();
  options.ground.voxel_xy = 2.0;
  const Costmap map = buildLocalCostmap(cloud, ground, options);
  int row = 0;
  int col = 0;
  map.worldToCell(1.0, 1.0, row, col);
  const std::size_t id = static_cast<std::size_t>(map.index(row, col));
  require(map.occupied[id] != 0 && (map.layer_mask[id] & layerBit(3)) != 0 &&
              (map.layer_mask[id] & layerBit(5)) == 0 && map.region[id] == 3,
          "可靠地面上的高空实体没有独立记录");
  require(map.isFree(row, col, false), "高于车辆净空的实体错误阻挡可靠地面");
}

void testPendingAndAcceptedLayersRespectMinimumPoints() {
  auto cloud = makeCloud();
  addPoint(cloud, 0.0, 0.0, 0.0);
  addPoint(cloud, 2.0, 2.0, 0.0);
  addPoint(cloud, 1.0, 1.0, 0.0);
  addPoint(cloud, 1.0, 1.0, 0.1);
  addPoint(cloud, 1.0, 1.0, 0.5);
  addPoint(cloud, 1.0, 1.0, 0.5);
  addPoint(cloud, 1.0, 1.0, 2.2);
  addPoint(cloud, 1.0, 1.0, 2.2);
  GroundResult ground = onePlaneGround();
  addPoint(ground.ground, 1.0, 1.0, 0.0);
  addPoint(ground.obstacles, 1.0, 1.0, 0.1);
  addPoint(ground.obstacles, 1.0, 1.0, 0.5);
  addPoint(ground.obstacles, 1.0, 1.0, 0.5);
  addPoint(ground.obstacles, 1.0, 1.0, 2.2);
  addPoint(ground.obstacles, 1.0, 1.0, 2.2);
  auto options = testOptions();
  options.ground.voxel_xy = 2.0;
  options.min_points_per_cell = 2;
  const Costmap map = buildLocalCostmap(cloud, ground, options);
  int row = 0;
  int col = 0;
  map.worldToCell(1.0, 1.0, row, col);
  const std::size_t id = static_cast<std::size_t>(map.index(row, col));
  require((map.layer_mask[id] & layerBit(1)) != 0 &&
              (map.layer_mask[id] & layerBit(3)) != 0 &&
              (map.layer_mask[id] & layerBit(2)) == 0 &&
              (map.layer_mask[id] & layerBit(7)) != 0 && map.occupied[id] != 0,
          "低证据实体、致命和高空层没有按最小点数并存");
  require(map.low_points->empty() && map.body_points->size() == 2 &&
              map.high_points->size() == 2 && map.unclassified_points->size() == 1,
          "类别点云没有与最小点数验收结果一致");
  require(std::fabs(map.ceiling_z[id] - 0.5) < 1e-6,
          "净空高度错误采用了未达阈值的低障点");
  require(map.region[id] == 1 && map.lethal[id] != 0,
          "待定与致命实体同格时兼容摘要未保守阻挡");
}

GroundResult twoStepGround() {
  GroundResult ground;
  LocalPlane left;
  left.x = 0.0;
  left.y = 0.5;
  left.size = 1.0;
  left.plane.valid = true;
  LocalPlane right = left;
  right.x = 1.0;
  right.plane.c = 1.0;
  ground.patches.push_back(left);
  ground.patches.push_back(right);
  return ground;
}

void testClearlyNearestRoadReferenceWins() {
  auto cloud = makeCloud();
  addPoint(cloud, 0.0, 0.0, 0.0);
  addPoint(cloud, 2.0, 1.0, 1.0);
  addPoint(cloud, 0.5, 0.5, 0.0);
  addPoint(cloud, 1.1, 0.5, 1.0);
  addPoint(cloud, 0.99, 0.5, 1.1);
  GroundResult ground = twoStepGround();
  addPoint(ground.ground, 0.5, 0.5, 0.0);
  addPoint(ground.ground, 1.1, 0.5, 1.0);
  addPoint(ground.obstacles, 0.99, 0.5, 1.1);
  auto options = testOptions();
  options.ground.support_radius = 0.05;
  options.obstacle_ground_radius = 1.0;
  const Costmap map = buildLocalCostmap(cloud, ground, options);
  int row = 0;
  int col = 0;
  map.worldToCell(0.99, 0.5, row, col);
  const std::size_t id = static_cast<std::size_t>(map.index(row, col));
  require((map.layer_mask[id] & layerBit(2)) != 0 &&
              (map.layer_mask[id] & layerBit(1)) == 0 &&
              (map.layer_mask[id] & layerBit(7)) == 0,
          "障碍没有采用明显最近道路分量的局部平面");
}

void testDiscontinuousCrossPatchReferenceStaysPending() {
  auto cloud = makeCloud();
  addPoint(cloud, 0.0, 0.0, 0.0);
  addPoint(cloud, 2.0, 1.0, 1.0);
  addPoint(cloud, 0.5, 0.5, 0.0);
  addPoint(cloud, 1.1, 0.5, 1.0);
  addPoint(cloud, 0.99, 0.5, 0.5);
  GroundResult ground = twoStepGround();
  addPoint(ground.ground, 0.5, 0.5, 0.0);
  addPoint(ground.ground, 1.1, 0.5, 1.0);
  addPoint(ground.obstacles, 0.99, 0.5, 0.5);
  auto options = testOptions();
  options.ground.support_radius = 0.05;
  options.obstacle_ground_radius = 0.3;
  const Costmap map = buildLocalCostmap(cloud, ground, options);
  int row = 0;
  int col = 0;
  map.worldToCell(0.99, 0.5, row, col);
  const std::size_t id = static_cast<std::size_t>(map.index(row, col));
  require(map.occupied[id] != 0 && (map.layer_mask[id] & layerBit(7)) != 0 &&
              (map.layer_mask[id] & layerBit(1)) == 0 &&
              (map.layer_mask[id] & layerBit(5)) == 0,
          "跨不连续台阶的参考没有保留为高度待定实体");
}

void testMissingLocalPatchUsesConsistentNeighbourReference() {
  auto cloud = makeCloud();
  addPoint(cloud, 0.0, 0.0, 0.0);
  addPoint(cloud, 2.0, 1.0, 0.0);
  addPoint(cloud, 0.9, 0.5, 0.0);
  addPoint(cloud, 1.1, 0.5, 0.5);
  GroundResult ground;
  LocalPlane patch;
  patch.size = 1.0;
  patch.plane.valid = true;
  ground.patches.push_back(patch);
  addPoint(ground.ground, 0.9, 0.5, 0.0);
  addPoint(ground.obstacles, 1.1, 0.5, 0.5);
  auto options = testOptions();
  options.ground.support_radius = 0.05;
  options.obstacle_ground_radius = 0.4;
  const Costmap map = buildLocalCostmap(cloud, ground, options);
  int row = 0;
  int col = 0;
  map.worldToCell(1.1, 0.5, row, col);
  const std::size_t id = static_cast<std::size_t>(map.index(row, col));
  require((map.layer_mask[id] & layerBit(1)) != 0 &&
              (map.layer_mask[id] & layerBit(7)) == 0,
          "缺少所属局部块时未采用连续邻域平面参考");
}

void testDistantStepDoesNotVetoNearestRoadReference() {
  auto cloud = makeCloud();
  addPoint(cloud, 0.0, 0.0, 0.0);
  addPoint(cloud, 2.1, 1.0, 1.0);
  addPoint(cloud, 0.9, 0.5, 0.0);
  addPoint(cloud, 2.1, 0.5, 1.0);
  addPoint(cloud, 1.1, 0.5, 0.1);
  GroundResult ground;
  LocalPlane left;
  left.size = 1.0;
  left.plane.valid = true;
  LocalPlane right = left;
  right.x = 2.0;
  right.plane.c = 1.0;
  ground.patches.push_back(left);
  ground.patches.push_back(right);
  addPoint(ground.ground, 0.9, 0.5, 0.0);
  addPoint(ground.ground, 2.1, 0.5, 1.0);
  addPoint(ground.obstacles, 1.1, 0.5, 0.1);
  auto options = testOptions();
  options.ground.support_radius = 0.05;
  options.obstacle_ground_radius = 1.1;
  const Costmap map = buildLocalCostmap(cloud, ground, options);
  int row = 0;
  int col = 0;
  map.worldToCell(1.1, 0.5, row, col);
  const std::size_t id = static_cast<std::size_t>(map.index(row, col));
  require((map.layer_mask[id] & layerBit(2)) != 0 &&
              (map.layer_mask[id] & layerBit(7)) == 0,
          "明显更远的台阶仍错误否决最近道路参考");
}

void testWallBeyondOneMetreUsesRoadReferenceWithoutGroundSupport() {
  auto cloud = makeCloud();
  addPoint(cloud, 0.0, 0.0, 0.0);
  addPoint(cloud, 3.0, 1.0, 0.0);
  addPoint(cloud, 0.5, 0.5, 0.0);
  addPoint(cloud, 2.2, 0.5, 0.6);
  GroundResult ground = onePlaneGround();
  addPoint(ground.ground, 0.5, 0.5, 0.0);
  addPoint(ground.obstacles, 2.2, 0.5, 0.6);
  auto options = testOptions();
  options.ground.support_radius = 0.05;
  options.obstacle_ground_radius = 3.0;
  const Costmap map = buildLocalCostmap(cloud, ground, options);
  int row = 0;
  int col = 0;
  map.worldToCell(2.2, 0.5, row, col);
  const std::size_t id = static_cast<std::size_t>(map.index(row, col));
  require((map.layer_mask[id] & layerBit(1)) != 0 &&
              std::isfinite(map.reference_ground_z[id]),
          "超过一米的墙边遮挡没有取得有限道路高度参照");
  require(!std::isfinite(map.ground_z[id]) && !map.isFree(row, col, false),
          "墙体分类参考错误填充成可通行地面");
}

void testContinuousSlopeUsesPointHeightWithinRoadComponent() {
  auto cloud = makeCloud();
  GroundResult ground;
  LocalPlane left;
  left.x = 0.0;
  left.y = 0.5;
  left.size = 1.0;
  left.plane.valid = true;
  LocalPlane right = left;
  right.x = 1.0;
  right.plane.a = 0.3;
  right.plane.c = -0.3;
  ground.patches.push_back(left);
  ground.patches.push_back(right);
  for (double x = 0.0; x <= 2.0; x += 0.2) {
    const double z = x <= 1.0 ? 0.0 : 0.3 * x - 0.3;
    addPoint(cloud, x, 0.5, z);
    addPoint(ground.ground, x, 0.5, z);
  }
  addPoint(cloud, 2.2, 0.5, 0.395);
  addPoint(ground.obstacles, 2.2, 0.5, 0.395);
  auto options = testOptions();
  options.ground.support_radius = 0.31;
  const Costmap map = buildLocalCostmap(cloud, ground, options);
  int row = 0;
  int col = 0;
  map.worldToCell(2.2, 0.5, row, col);
  const std::size_t id = static_cast<std::size_t>(map.index(row, col));
  require((map.layer_mask[id] & layerBit(2)) != 0 &&
              (map.layer_mask[id] & layerBit(7)) == 0,
          "连续坡面没有按障碍真实点位局部高程分类");
}

void testEquidistantDisconnectedRoadsStayPending() {
  auto cloud = makeCloud();
  addPoint(cloud, 0.0, 0.0, 0.0);
  addPoint(cloud, 3.0, 1.0, 1.0);
  addPoint(cloud, 0.5, 0.5, 0.0);
  addPoint(cloud, 2.5, 0.5, 1.0);
  addPoint(cloud, 1.5, 0.5, 0.6);
  GroundResult ground;
  LocalPlane lower;
  lower.size = 1.0;
  lower.plane.valid = true;
  LocalPlane upper = lower;
  upper.x = 2.0;
  upper.plane.c = 1.0;
  ground.patches.push_back(lower);
  ground.patches.push_back(upper);
  addPoint(ground.ground, 0.5, 0.5, 0.0);
  addPoint(ground.ground, 2.5, 0.5, 1.0);
  addPoint(ground.obstacles, 1.5, 0.5, 0.6);
  auto options = testOptions();
  options.ground.support_radius = 0.05;
  options.obstacle_ground_radius = 3.0;
  const Costmap map = buildLocalCostmap(cloud, ground, options);
  int row = 0;
  int col = 0;
  map.worldToCell(1.5, 0.5, row, col);
  const std::size_t id = static_cast<std::size_t>(map.index(row, col));
  require(map.occupied[id] != 0 && map.unclassified[id] != 0 &&
              (map.layer_mask[id] & layerBit(7)) != 0 &&
              (map.layer_mask[id] & layerBit(1)) == 0,
          "近似等距的多层道路冲突没有保守保留为待定实体");
}

void testCoexistingObstacleLayers() {
  auto cloud = makeCloud();
  addPoint(cloud, 0.0, 0.0, 0.0);
  addPoint(cloud, 2.0, 2.0, 0.0);
  addPoint(cloud, 1.0, 1.0, 0.0);
  addPoint(cloud, 1.0, 1.0, 0.1);
  addPoint(cloud, 1.0, 1.0, 0.5);
  addPoint(cloud, 1.0, 1.0, 2.2);
  GroundResult ground = onePlaneGround();
  addPoint(ground.ground, 1.0, 1.0, 0.0);
  addPoint(ground.obstacles, 1.0, 1.0, 0.1);
  addPoint(ground.obstacles, 1.0, 1.0, 0.5);
  addPoint(ground.obstacles, 1.0, 1.0, 2.2);
  auto options = testOptions();
  options.ground.voxel_xy = 2.0;
  const Costmap map = buildLocalCostmap(cloud, ground, options);
  int row = 0;
  int col = 0;
  map.worldToCell(1.0, 1.0, row, col);
  const std::size_t id = static_cast<std::size_t>(map.index(row, col));
  const std::uint8_t wanted = static_cast<std::uint8_t>(layerBit(1) | layerBit(2) |
                                                         layerBit(3));
  require((map.layer_mask[id] & wanted) == wanted,
          "同格低障、致命和高空层没有同时保留");
  require(map.region[id] == 1 && map.isLethal(row, col),
          "多层障碍的兼容摘要未保持致命优先");
  require(map.occupied[id] != 0 && (map.layer_mask[id] & layerBit(5)) == 0,
          "已分类的多层实体仍被标成空未知空间");
  require(map.low_points->size() == 1 && map.body_points->size() == 1 &&
              map.high_points->size() == 1,
          "原地图坐标障碍分层点云不完整");
}

void testTerrainLimitSwitch() {
  auto cloud = makeCloud();
  GroundResult ground = onePlaneGround(2.0, 1.0);
  for (double x = 0.0; x <= 2.0; x += 0.2) {
    for (double y = 0.0; y <= 1.0; y += 0.2) {
      addPoint(cloud, x, y, x);
      addPoint(ground.ground, x, y, x);
    }
  }
  auto options = testOptions();
  options.ground.voxel_xy = 2.0;
  options.ground.max_step = 0.15;
  const Costmap default_map = buildLocalCostmap(cloud, ground, options);
  for (std::uint8_t layers : default_map.layer_mask) {
    require((layers & layerBit(6)) == 0, "默认模式仍计算地形超限层");
  }
  options.enable_terrain_limits = true;
  const Costmap terrain_map = buildLocalCostmap(cloud, ground, options);
  bool found = false;
  for (std::size_t id = 0; id < terrain_map.layer_mask.size(); ++id) {
    if ((terrain_map.layer_mask[id] & layerBit(6)) == 0) continue;
    found = true;
    require(terrain_map.lethal[id] != 0, "显式地形超限未保持规划阻挡");
  }
  require(found, "显式启用地形超限后没有标记台阶/陡坡");
}

void testCoverageRejectsLocalNoise() {
  auto points = makeCloud();
  for (double x = 0.0; x <= 0.1; x += 0.05) {
    for (double y = 0.0; y <= 0.1; y += 0.05) addPoint(points, x, y, 0.0);
  }
  for (int i = 0; i < 20; ++i) {
    addPoint(points, 0.2 + 0.08 * (i % 5), 0.2 + 0.2 * (i / 5), 0.8);
  }
  auto options = testOptions();
  options.ground.voxel_xy = 2.0;
  options.ground.cluster_tolerance = 0.2;
  const GroundResult ground = fitLocalGround(points, options.ground);
  require(!ground.patches.empty() && !ground.patches[0].plane.valid,
          "局部几个低点不应通过平面覆盖校验");
  require(!ground.patches[0].recovered,
          "稀疏低点不应被低分位回收为地面");
  require(ground.ground->empty(), "覆盖不足的低点被写成地面");
}

void testLowerPercentileRecoversWallContaminatedGround() {
  auto points = makeCloud();
  // 左块只有稀疏但覆盖充分的道路点；同一位置的密集墙低段会污染 30% 候选。
  for (double x = 0.0; x < 2.0; x += 0.5) {
    for (double y = 0.0; y < 2.0; y += 0.5) addPoint(points, x, y, 0.0);
  }
  for (int i = 1; i <= 300; ++i) addPoint(points, 1.0, 1.0, 0.01 * i);
  // 右块是首次拟合成功的原锚点，与回收块在共享边界连续。
  for (double x = 2.0; x < 4.0; x += 0.5) {
    for (double y = 0.0; y < 2.0; y += 0.5) addPoint(points, x, y, 0.0);
  }
  auto options = testOptions();
  options.ground.voxel_xy = 2.0;
  options.ground.cluster_tolerance = 0.51;
  const GroundResult ground = fitLocalGround(points, options.ground);
  require(ground.patches.size() == 2, "墙体污染回收测试的局部块数量错误");
  const auto& recovered = ground.patches[0];
  const auto& anchor = ground.patches[1];
  require(recovered.plane.valid && recovered.recovered,
          "密集墙污染下未用更低分位恢复连续道路地面");
  require(anchor.plane.valid && !anchor.recovered &&
              std::fabs(anchor.plane.a) < 1e-6 && std::fabs(anchor.plane.b) < 1e-6 &&
              std::fabs(anchor.plane.c) < 1e-6,
          "低分位回收改变了原有效锚点平面");
  const Costmap map = buildLocalCostmap(points, ground, options);
  int row = 0;
  int col = 0;
  map.worldToCell(0.5, 0.5, row, col);
  require(std::isfinite(map.ground_z[static_cast<std::size_t>(map.index(row, col))]),
          "已接收回收面没有以真实内点提供道路支撑");
}

void testContinuousLocalSurfaceGrowthKeepsSafetyBands() {
  auto points = makeCloud();
  // 前70%是严格种子，后30%连续下降到-27cm；末端超出粗面12cm后仍应由细格同层面接续。
  for (double x = 0.0; x < 6.0 - 1e-9; x += 0.1) {
    const double z = x <= 4.2 + 1e-9 ? 0.0 : -0.27 * (x - 4.2) / 1.8;
    for (double y = 0.0; y < 6.0 - 1e-9; y += 0.1) addPoint(points, x, y, z);
  }
  // 面状6.5/8/12cm台阶与锐边负坑均不能借局部面变成地面。
  addSurface(points, 1.2, 1.4, 2.8, 3.0, 0.1, 0.0, 0.0, 0.065);
  addSurface(points, 1.8, 2.0, 2.8, 3.0, 0.1, 0.0, 0.0, 0.080);
  addSurface(points, 2.4, 2.6, 2.8, 3.0, 0.1, 0.0, 0.0, 0.120);
  addSurface(points, 3.0, 3.2, 2.8, 3.0, 0.1, 0.0, 0.0, -0.080);
  addSurface(points, 3.6, 3.8, 2.8, 3.0, 0.1, 0.0, 0.0, -0.200);
  auto options = testOptions();
  options.ground.voxel_xy = 6.0;
  options.ground.cluster_tolerance = 0.30;
  options.ground.inlier_threshold = 0.12;
  options.ground.classification_threshold = 0.06;
  options.ground.max_rms = 0.08;
  const GroundResult ground = fitLocalGround(points, options.ground);
  require(ground.patches.size() == 1 && ground.patches[0].plane.valid,
          "连续负曲面未得到有效粗平面");
  const auto& patch = ground.patches[0];
  const int tail_surface = patch.surfaceIndexAt(5.9, 3.0);
  require(tail_surface >= 0 &&
              std::fabs(patch.height(5.9, 3.0, tail_surface) -
                        patch.plane.height(5.9, 3.0)) > 0.12,
          "连续负曲面末端没有生长出超出粗平面容差的局部面");
  bool tail_is_ground = false;
  for (const auto& point : ground.ground->points) {
    if (point.x > 5.85F && std::fabs(point.y - 3.0F) < 0.06F && point.z < -0.20F) {
      tail_is_ground = true;
      break;
    }
  }
  require(tail_is_ground, "连续负曲面末端仍被错误保留为非地面");

  const Costmap map = buildLocalCostmap(points, ground, options);
  int tail_row = 0;
  int tail_col = 0;
  map.worldToCell(5.9F, 3.0F, tail_row, tail_col);
  const std::size_t tail_id = static_cast<std::size_t>(map.index(tail_row, tail_col));
  require(std::isfinite(map.ground_z[tail_id]) &&
              map.ground_z[tail_id] - patch.plane.height(5.9, 3.0) < -0.12,
          "车辆地面高度没有使用同一个局部面");
  for (float x : {1.3F, 1.9F, 2.5F}) {
    int row = 0;
    int col = 0;
    map.worldToCell(x, 3.0, row, col);
    const std::size_t id = static_cast<std::size_t>(map.index(row, col));
    require((map.layer_mask[id] & layerBit(2)) != 0 && map.lethal[id] != 0,
            "6.5/8/12厘米平台被局部面错误吞掉，x="+std::to_string(x));
  }
  for (float x : {3.1F, 3.7F}) {
    int pit_row = 0;
    int pit_col = 0;
    map.worldToCell(x, 3.0F, pit_row, pit_col);
    const std::size_t pit_id = static_cast<std::size_t>(map.index(pit_row, pit_col));
    require(map.unclassified[pit_id] != 0 && map.region[pit_id] == 7 &&
                map.lethal[pit_id] != 0,
            "锐边-8厘米坑或-20厘米下层点被局部面错误放行，x="+
                std::to_string(x));
  }
  auto disabled_options = options;
  disabled_options.ground.enable_surface_growth = false;
  const GroundResult without_growth = fitLocalGround(points, disabled_options.ground);
  const bool has_grown_surface = std::any_of(without_growth.patches.begin(), without_growth.patches.end(),
      [](const LocalPlane& candidate) {
        return std::any_of(candidate.local_surfaces.begin(), candidate.local_surfaces.end(),
            [](const LocalSurface& surface) { return surface.plane.valid; });
      });
  require(!has_grown_surface,
          "关闭局部面生长后仍生成了RANSAC种子以外的细格地面模型");
}

void testZeroGroundSupportRadiusKeepsOnlyExactCellEvidence() {
  auto cloud = makeCloud();
  GroundResult ground = supportedFlatGround(cloud);
  auto options = testOptions();
  // 该手工平面覆盖2m见方，地面粗块也按2m设置，确保边缘点仍命中有效来源块。
  options.ground.voxel_xy = 2.0;
  options.ground.support_radius = 0.0;
  options.enable_ground_completion = false;

  // 输入点落在格边而不是格心。零半径应保留观测点自身栅格的地面，
  // 但不能向四周扩展；同时覆盖 support_cells=ceil(0/resolution) 的无除零路径。
  const Costmap map = buildLocalCostmap(cloud, ground, options);
  for (const auto& point : ground.ground->points) {
    int row=0,col=0;
    map.worldToCell(point.x,point.y,row,col);
    require(map.inBounds(row,col) && std::isfinite(map.ground_z[map.index(row,col)]),
            "零支撑半径丢弃了真实观测所在栅格的地面证据");
  }
  require(!std::isfinite(map.ground_z[map.index(0,0)]),
          "零支撑半径把地面高程扩散到了没有观测点的邻接边缘栅格");
}

void testContinuousUphillGrowsBeyondCoarsePlane() {
  auto points = makeCloud();
  // 粗面由前70%的平地锚定，后段持续上爬27cm；相邻细格增量小于6cm。
  for (double x = 0.0; x < 6.0 - 1e-9; x += 0.1) {
    const double z = x <= 4.2 + 1e-9 ? 0.0 : 0.27 * (x - 4.2) / 1.8;
    for (double y = 0.0; y < 6.0 - 1e-9; y += 0.1) addPoint(points, x, y, z);
  }
  auto options = testOptions();
  options.ground.voxel_xy = 6.0;
  options.ground.cluster_tolerance = 0.30;
  options.ground.inlier_threshold = 0.12;
  options.ground.classification_threshold = 0.06;
  options.ground.max_rms = 0.08;
  const GroundResult ground = fitLocalGround(points, options.ground);
  require(ground.patches.size() == 1 && ground.patches[0].plane.valid,
          "连续上坡未得到有效粗平面");
  const auto& patch = ground.patches[0];
  const int tail_surface = patch.surfaceIndexAt(5.9, 3.0);
  require(tail_surface >= 0 &&
              patch.height(5.9, 3.0, tail_surface) - patch.plane.height(5.9, 3.0) > 0.12,
          "连续上坡末端没有生长出超出粗平面12厘米的局部面");
  bool tail_is_ground = false;
  for (const auto& point : ground.ground->points) {
    if (point.x > 5.85F && std::fabs(point.y - 3.0F) < 0.06F && point.z > 0.20F) {
      tail_is_ground = true;
      break;
    }
  }
  require(tail_is_ground, "连续上坡末端被误判为低障或待定实体");
  const Costmap map = buildLocalCostmap(points, ground, options);
  int row = 0;
  int col = 0;
  map.worldToCell(5.9, 3.0, row, col);
  const std::size_t id = static_cast<std::size_t>(map.index(row, col));
  require(std::isfinite(map.ground_z[id]) &&
              map.ground_z[id] - patch.plane.height(5.9, 3.0) > 0.12,
          "车辆高度没有采用连续上坡的局部地面高度");
}

void testAreaRaisedStepIsNotGrownAsGround() {
  auto points = makeCloud();
  // 中央1m×1m的8cm台阶替换原地面，覆盖多个0.3m细格，不能由平行局部面跨边界吞入。
  for (double x = 0.0; x < 3.0 - 1e-9; x += 0.1) {
    for (double y = 0.0; y < 3.0 - 1e-9; y += 0.1) {
      const bool platform = x >= 1.0 && x < 2.0 && y >= 1.0 && y < 2.0;
      addPoint(points, x, y, platform ? 0.08 : 0.0);
    }
  }
  auto options = testOptions();
  options.ground.voxel_xy = 3.0;
  options.ground.cluster_tolerance = 0.30;
  options.ground.inlier_threshold = 0.12;
  options.ground.classification_threshold = 0.06;
  const GroundResult ground = fitLocalGround(points, options.ground);
  bool platform_became_ground = false;
  for (const auto& point : ground.ground->points) {
    if (point.x >= 1.0F && point.x < 2.0F && point.y >= 1.0F && point.y < 2.0F &&
        point.z > 0.07F) {
      platform_became_ground = true;
      break;
    }
  }
  require(!platform_became_ground, "跨多个细格的8厘米台阶被区域生长吞为地面");
  const Costmap map = buildLocalCostmap(points, ground, options);
  int row = 0;
  int col = 0;
  map.worldToCell(1.5, 1.5, row, col);
  const std::size_t id = static_cast<std::size_t>(map.index(row, col));
  require((map.layer_mask[id] & layerBit(2)) != 0 && map.lethal[id] != 0,
          "面状8厘米台阶没有保留为阻挡的低障层");
}

void testLocalSurfaceDoesNotBiasSymmetricFlatNoise() {
  auto points = makeCloud();
  for (double x = 0.0; x < 2.0 - 1e-9; x += 0.1) {
    for (double y = 0.0; y < 2.0 - 1e-9; y += 0.1) {
      addPoint(points, x, y, ((static_cast<int>(std::round(x * 10.0)) +
                               static_cast<int>(std::round(y * 10.0))) % 2 == 0)
                                  ? -0.020
                                  : 0.020);
    }
  }
  auto options = testOptions();
  options.ground.voxel_xy = 2.0;
  options.ground.low_percentile = 100.0;
  options.ground.inlier_threshold = 0.12;
  options.ground.classification_threshold = 0.06;
  options.ground.max_rms = 0.08;
  const GroundResult ground = fitLocalGround(points, options.ground);
  require(ground.patches.size() == 1 && ground.patches[0].plane.valid,
          "平坦对称噪声未得到有效地面");
  const auto& patch = ground.patches[0];
  const int surface = patch.surfaceIndexAt(1.0, 1.0);
  require(surface >= 0 && std::fabs(patch.height(1.0, 1.0, surface)) < 0.01,
          "平坦对称噪声被局部面系统性抬高或压低");
}

void testLocalSurfaceExtrapolatesToWallReference() {
  auto cloud = makeCloud();
  addPoint(cloud, 0.0, 0.0, -0.08);
  addPoint(cloud, 3.0, 1.0, 0.26);
  addPoint(cloud, 0.5, 0.5, -0.08);
  addPoint(cloud, 2.2, 0.5, 0.26);
  GroundResult ground = onePlaneGround();
  auto& patch = ground.patches[0];
  patch.surface_resolution = 1.0;
  patch.surface_cols = 2;
  patch.surface_rows = 2;
  Plane local = patch.plane;
  local.c = -0.08;
  local.valid = true;
  patch.local_surfaces.assign(4, LocalSurface{local, 9});
  addPoint(ground.ground, 0.5, 0.5, -0.08);
  addPoint(ground.obstacles, 2.2, 0.5, 0.26);
  auto options = testOptions();
  options.ground.voxel_xy = 2.0;
  options.ground.inlier_threshold = 0.12;
  options.ground.classification_threshold = 0.06;
  options.obstacle_ground_radius = 3.0;
  const Costmap map = buildLocalCostmap(cloud, ground, options);
  int row = 0;
  int col = 0;
  map.worldToCell(2.2, 0.5, row, col);
  const std::size_t id = static_cast<std::size_t>(map.index(row, col));
  require((map.layer_mask[id] & layerBit(1)) != 0 &&
              (map.layer_mask[id] & layerBit(2)) == 0 &&
              map.reference_ground_z[id] < -0.07,
          "墙外障碍没有沿选中道路支撑的残差高度外推");
}

void testFineBoundaryKeepsGroundDespiteCoarseConflict() {
  auto cloud = makeCloud();
  // 仅用来固定5个手工粗块的地图范围；中心地面点另行加入 ground.ground。
  addPoint(cloud, 0.0, 0.0, 2.0);
  addPoint(cloud, 3.0, 3.0, 2.0);
  addPoint(cloud, 1.5, 1.5, 0.0);
  GroundResult ground;
  // 中心粗面与四邻粗面相差30cm，旧粗面门禁会完全排除中心；实际细面在
  // 每条公共边均为0m，地图必须保留中心真实地面来源。
  ground.patches.push_back(manualSurfacePatch(1.0, 1.0, 0.0, 0.0));
  ground.patches.push_back(manualSurfacePatch(0.0, 1.0, 0.30, 0.0));
  ground.patches.push_back(manualSurfacePatch(2.0, 1.0, 0.30, 0.0));
  ground.patches.push_back(manualSurfacePatch(1.0, 0.0, 0.30, 0.0));
  ground.patches.push_back(manualSurfacePatch(1.0, 2.0, 0.30, 0.0));
  addPoint(ground.ground, 1.5, 1.5, 0.0);
  auto options = testOptions();
  options.ground.voxel_xy = 1.0;
  options.ground.max_step = 0.15;
  const Costmap map = buildLocalCostmap(cloud, ground, options);
  require(std::isfinite(map.groundAt(1.5, 1.5)),
          "细面公共边连续时仍被粗面多数门禁删除地面支撑");
}

void testFineBoundaryRejectsActualStep() {
  auto cloud = makeCloud();
  addPoint(cloud, 0.0, 0.0, 2.0);
  addPoint(cloud, 3.0, 3.0, 2.0);
  addPoint(cloud, 1.5, 1.5, 0.0);
  GroundResult ground;
  ground.patches.push_back(manualSurfacePatch(1.0, 1.0, 0.0, 0.0));
  // 细面本身在共享边也有30cm真断层，不能借新逻辑绕过原有安全门。
  ground.patches.push_back(manualSurfacePatch(0.0, 1.0, 0.30, 0.30));
  ground.patches.push_back(manualSurfacePatch(2.0, 1.0, 0.30, 0.30));
  ground.patches.push_back(manualSurfacePatch(1.0, 0.0, 0.30, 0.30));
  ground.patches.push_back(manualSurfacePatch(1.0, 2.0, 0.30, 0.30));
  addPoint(ground.ground, 1.5, 1.5, 0.0);
  auto options = testOptions();
  options.ground.voxel_xy = 1.0;
  options.ground.max_step = 0.15;
  const Costmap map = buildLocalCostmap(cloud, ground, options);
  require(!std::isfinite(map.groundAt(1.5, 1.5)),
          "细面公共边真断层被错误放行成可通行地面");
}

void testSparseCoarseSeedPreservesSourceAndSupportRadius() {
  auto cloud = makeCloud();
  // 第二个点只扩展地图范围，并不是地面观测；它不能借粗面被无限放行。
  addPoint(cloud, 0.95, 0.5, -0.08);
  addPoint(cloud, 1.20, 0.5, -0.08);
  addPoint(cloud, 1.80, 0.5, -0.08);
  GroundResult ground = onePlaneGround(2.0, 0.0, 0.0, -0.08);
  // 没有细面时，这个点代表严格粗RANSAC种子，来源面必须明确为-1。
  addPoint(ground.ground, 0.95, 0.5, -0.08);
  auto options = testOptions();
  options.ground.voxel_xy = 2.0;
  options.resolution = 0.1;
  options.ground.support_radius = 0.31;
  const Costmap map = buildLocalCostmap(cloud, ground, options);
  int near_row = 0;
  int near_col = 0;
  map.worldToCell(1.20, 0.5, near_row, near_col);
  const std::size_t near = static_cast<std::size_t>(map.index(near_row, near_col));
  require(std::isfinite(map.ground_z[near]) && map.ground_patch[near] == 0 &&
              map.ground_surface[near] == -1 &&
              std::fabs(map.ground_z[near] + 0.08) < 1e-6,
          "稀疏严格粗面种子没有在原支撑半径内保留实际来源");

  int far_row = 0;
  int far_col = 0;
  map.worldToCell(1.80, 0.5, far_row, far_col);
  const std::size_t far = static_cast<std::size_t>(map.index(far_row, far_col));
  require(!std::isfinite(map.ground_z[far]) && map.ground_patch[far] == -1 &&
              map.ground_surface[far] == -1,
          "稀疏粗面种子错误填充了支撑半径外的无观测格");

  for (std::size_t id = 0; id < map.ground_z.size(); ++id) {
    if (std::isfinite(map.ground_z[id])) {
      require(map.ground_patch[id] >= 0 &&
                  static_cast<std::size_t>(map.ground_patch[id]) < ground.patches.size() &&
                  map.ground_surface[id] == -1,
              "有限地面高度缺少严格粗面来源标记");
    } else {
      require(map.ground_patch[id] == -1 && map.ground_surface[id] == -1,
              "无支撑格残留了错误的地面来源");
    }
  }
}

void testEmptyMapKeepsGroundSourceArraysAligned() {
  const Costmap map = buildLocalCostmap(makeCloud(), GroundResult{}, testOptions());
  require(map.ground_z.size() == 1 && map.ground_patch.size() == map.ground_z.size() &&
              map.ground_surface.size() == map.ground_z.size() &&
              map.ground_patch[0] == -1 && map.ground_surface[0] == -1,
          "空输入代价地图没有初始化地面来源数组");
}

void testLocalSurfaceSourceSupportsInvalidTargetFineCell() {
  auto cloud = makeCloud();
  addPoint(cloud, 0.95, 0.5, -0.08);
  addPoint(cloud, 1.20, 0.5, -0.08);
  GroundResult ground = onePlaneGround(2.0);
  auto& patch = ground.patches[0];
  patch.surface_resolution = 1.0;
  patch.surface_cols = 2;
  patch.surface_rows = 2;
  patch.local_surfaces.assign(4, LocalSurface{});
  Plane local;
  local.c = -0.08;
  local.valid = true;
  patch.local_surfaces[0] = {local, 9};
  addPoint(ground.ground, 0.95, 0.5, -0.08);
  auto options = testOptions();
  options.ground.voxel_xy = 2.0;
  options.resolution = 0.1;
  options.ground.support_radius = 0.31;
  const Costmap map = buildLocalCostmap(cloud, ground, options);
  int row = 0;
  int col = 0;
  map.worldToCell(1.20, 0.5, row, col);
  const std::size_t id = static_cast<std::size_t>(map.index(row, col));
  require(std::isfinite(map.ground_z[id]) && map.ground_patch[id] == 0 &&
              map.ground_surface[id] == 0 && std::fabs(map.ground_z[id] + 0.08) < 1e-6,
          "无效目标细格没有沿实际局部面来源在支撑半径内计算高度");
}

void testSparseRansacSeedsSurviveWithoutFineSurface() {
  auto points = makeCloud();
  // 0.3m 稀疏采样可连成可靠粗平面，却不足以在每个0.45m细格独立拟合六点。
  addSurface(points, 0.0, 1.8, 0.0, 1.8, 0.3, 0.0, 0.0, 0.0);
  auto options = testOptions();
  options.ground.voxel_xy = 2.0;
  options.ground.cluster_tolerance = 0.45;
  options.ground.inlier_threshold = 0.05;
  options.ground.classification_threshold = 0.03;
  options.resolution = 0.1;
  const GroundResult ground = fitLocalGround(points, options.ground);
  require(ground.patches.size() == 1 && ground.patches[0].plane.valid,
          "稀疏平面没有得到可靠粗RANSAC面");
  const bool has_surface = std::any_of(
      ground.patches[0].local_surfaces.begin(), ground.patches[0].local_surfaces.end(),
      [](const LocalSurface& surface) { return surface.plane.valid; });
  require(!has_surface && ground.ground->size() == points->size(),
          "无细面时严格RANSAC种子被错误丢弃或生成了未经验证细面");
  const Costmap map = buildLocalCostmap(points, ground, options);
  int row = 0;
  int col = 0;
  map.worldToCell(0.9, 0.9, row, col);
  const std::size_t id = static_cast<std::size_t>(map.index(row, col));
  require(std::isfinite(map.ground_z[id]) && map.ground_patch[id] == 0 &&
              map.ground_surface[id] == -1,
          "稀疏严格RANSAC种子的可通行高度没有保留粗面来源");
}

void testLowestReliableClusterWins() {
  auto points = makeCloud();
  addSurface(points, 0.0, 2.0, 0.0, 2.0, 0.1, 0.0, 0.0, 0.2);
  for (double x = 0.0; x <= 0.1; x += 0.05) {
    for (double y = 0.0; y <= 0.1; y += 0.05) addPoint(points, x, y, 0.0);
  }
  auto options = testOptions();
  options.ground.voxel_xy = 2.0;
  options.ground.cluster_tolerance = 0.12;
  options.ground.inlier_threshold = 0.04;
  options.ground.classification_threshold = 0.02;
  const GroundResult ground = fitLocalGround(points, options.ground);
  const Costmap map = buildLocalCostmap(points, ground, options);
  require(std::fabs(map.groundAt(1.0, 1.0) - 0.2) < 0.03,
          "覆盖不足的更低噪点压过了连续地面簇");
}

void testSeparatedLayersChooseLowerPlane() {
  auto points = makeCloud();
  addSurface(points, 0.0, 1.0, 0.0, 1.0, 0.05, 0.0, 0.0, 0.0);
  addSurface(points, 0.0, 1.0, 0.0, 1.0, 0.05, 0.0, 0.0, 0.15);
  auto options = testOptions();
  options.ground.low_percentile = 100.0;
  options.ground.cluster_tolerance = 0.08;
  options.ground.inlier_threshold = 0.03;
  options.ground.classification_threshold = 0.02;
  const GroundResult ground = fitLocalGround(points, options.ground);
  const Costmap map = buildLocalCostmap(points, ground, options);
  require(std::fabs(map.groundAt(0.5, 0.5)) < 0.03,
          "三维分层候选被合并或选择了上层平面");
}

void testInflationSwitch() {
  auto points = makeCloud();
  addSurface(points, 0.0, 2.0, 0.0, 2.0, 0.1, 0.0, 0.0, 0.0);
  addPoint(points, 1.0, 1.0, 0.5);
  const auto options = testOptions();
  const GroundResult ground = fitLocalGround(points, options.ground);
  const Costmap plain = buildLocalCostmap(points, ground, options);
  for (std::uint8_t value : plain.inflated) {
    require(value == 0, "未启用膨胀时仍写入膨胀标记");
  }

  auto inflated_options = options;
  inflated_options.enable_inflation = true;
  const Costmap inflated = buildLocalCostmap(points, ground, inflated_options);
  bool found = false;
  for (size_t i = 0; i < inflated.region.size(); ++i) {
    if (inflated.region[i] != 4) continue;
    found = true;
    require(inflated.base_region[i] == 0 && inflated.inflated[i] != 0,
            "显式膨胀后未保留基础自由类别");
  }
  require(found, "显式启用膨胀后没有膨胀格");
}

void testLocalHeightAndSlope() {
  auto points = makeCloud();
  addSurface(points, 0.0, 1.9, 0.0, 2.0, 0.1, 0.0, 0.0, 0.0);
  addSurface(points, 2.0, 4.0, 0.0, 2.0, 0.1, 0.05, 0.0, 0.10);
  const auto options = testOptions();
  const GroundResult ground = fitLocalGround(points, options.ground);
  const Costmap map = buildLocalCostmap(points, ground, options);
  require(std::fabs(map.groundAt(1.0, 1.0)) < 0.03,
          "左侧局部地面高度错误");
  require(map.groundAt(3.0, 1.0) > 0.20,
          "右侧坡面未保留原始高度起伏");
}

void testSparseTwentyDegreeSlopeKeepsOneLocalLayer() {
  auto points = makeCloud();
  // XY采样0.2m、坡度20°时，相邻X点Z差约7.3cm，不能按原始Z差切成多层。
  constexpr double slope = 0.36397023426620234;
  addSurface(points, 0.0, 1.8, 0.0, 1.8, 0.2, slope, 0.0, 0.0);
  auto options = testOptions();
  options.ground.voxel_xy = 2.0;
  options.ground.cluster_tolerance = 0.5;
  options.ground.inlier_threshold = 0.12;
  options.ground.classification_threshold = 0.06;
  const GroundResult ground = fitLocalGround(points, options.ground);
  require(ground.patches.size() == 1 && ground.patches[0].plane.valid,
          "20度稀疏坡面未得到有效粗面");
  const auto& patch = ground.patches[0];
  require(patch.surfaceIndexAt(1.25, 1.25) >= 0,
          "20度稀疏坡面因原始Z间隔被错误切断为无局部面");
  const Costmap map = buildLocalCostmap(points, ground, options);
  require(std::fabs(map.groundAt(1.25, 1.25) - slope * 1.3) < 0.06,
          "稀疏坡面的车辆地面高度没有使用同层局部面");
}

void testFlatToTwentyDegreeBreakKeepsContinuousGround() {
  constexpr double slope = 0.36397023426620234;
  for (double direction : {-1.0, 1.0}) {
    auto points = makeCloud();
    // 2m平地后接20°连续折坡。共享边界高程相同，但首个0.4m细格中心
    // 相对平地高差约7.3cm，超过当前6cm分类容差。
    for (int xi = 0; xi < 40; ++xi) {
      const double x = static_cast<double>(xi) * 0.1;
      const double z = x < 2.0 ? 0.0 : direction * slope * (x - 2.0);
      for (int yi = 0; yi < 20; ++yi) {
        addPoint(points, x, static_cast<double>(yi) * 0.1, z);
      }
    }
    auto options = testOptions();
    options.ground.voxel_xy = 4.0;
    options.ground.cluster_tolerance = 0.4;
    options.ground.inlier_threshold = 0.12;
    options.ground.classification_threshold = 0.06;
    options.ground.max_rms = 0.08;
    const GroundResult ground = fitLocalGround(points, options.ground);
    require(ground.patches.size() == 1 && ground.patches[0].plane.valid,
            "折坡未建立可靠粗面");
    const auto& patch = ground.patches[0];
    const int first_slope_surface = patch.surfaceIndexAt(2.2, 1.0);
    require(first_slope_surface >= 0 &&
                std::fabs(patch.height(2.2, 1.0, first_slope_surface) -
                          direction * slope * 0.2) < 0.03,
            "平地接20度连续折坡的首格未得到正确局部面");
    for (float x : {2.1F, 2.2F, 2.3F}) {
      const float expected = static_cast<float>(direction * slope * (x - 2.0F));
      bool point_is_ground = false;
      for (const auto& point : ground.ground->points) {
        if (std::fabs(point.x - x) < 1e-5F && std::fabs(point.y - 1.0F) < 1e-5F &&
            std::fabs(point.z - expected) < 1e-5F) {
          point_is_ground = true;
          break;
        }
      }
      require(point_is_ground,
              "折坡首格的完整原始坡点被父面窄条筛选遗漏，x="+
                  std::to_string(x));
    }
  }
}

void testAreaLoweredPitRemainsBlocked() {
  auto points = makeCloud();
  // 6m正常地面中的2m×2m、-8cm封闭替换地面坑必须保留为阻挡实体。
  for (int xi = 0; xi < 60; ++xi) {
    const double x = static_cast<double>(xi) * 0.1;
    for (int yi = 0; yi < 60; ++yi) {
      const double y = static_cast<double>(yi) * 0.1;
      const bool pit = x >= 2.0 && x < 4.0 && y >= 2.0 && y < 4.0;
      addPoint(points, x, y, pit ? -0.08 : 0.0);
    }
  }
  auto options = testOptions();
  options.ground.voxel_xy = 6.0;
  options.ground.cluster_tolerance = 0.4;
  options.ground.inlier_threshold = 0.12;
  options.ground.classification_threshold = 0.06;
  const GroundResult ground = fitLocalGround(points, options.ground);
  bool pit_became_ground = false;
  for (const auto& point : ground.ground->points) {
    if (point.x >= 2.0F && point.x < 4.0F && point.y >= 2.0F && point.y < 4.0F &&
        point.z < -0.07F) {
      pit_became_ground = true;
      break;
    }
  }
  require(!pit_became_ground,
          "2米见方的-8厘米低洼岛被错误放行");
  const Costmap map = buildLocalCostmap(points, ground, options);
  int row = 0;
  int col = 0;
  map.worldToCell(3.0, 3.0, row, col);
  const std::size_t id = static_cast<std::size_t>(map.index(row, col));
  require(map.lethal[id] != 0 && map.unclassified[id] != 0,
          "面积低坑没有保留为保守待定实体");
  require(std::isfinite(map.groundAt(1.0, 1.0)),
          "封闭低坑测试因整块粗面失败而没有保留周围正常地面");
}

void testWallAndFloorInOneFineCellKeepSeparateLayers() {
  auto points = makeCloud();
  addSurface(points, 0.0, 1.9, 0.0, 1.9, 0.1, 0.0, 0.0, 0.0);
  // 墙脚从5cm开始连续上升，按单纯Z间隔会和地面混成一个细格高度串。
  for (double y = 0.0; y <= 1.9; y += 0.1) {
    for (double z = 0.05; z <= 1.0; z += 0.05) addPoint(points, 0.6, y, z);
  }
  auto options = testOptions();
  options.ground.voxel_xy = 2.0;
  options.ground.cluster_tolerance = 0.4;
  options.ground.inlier_threshold = 0.12;
  options.ground.classification_threshold = 0.06;
  const GroundResult ground = fitLocalGround(points, options.ground);
  require(!ground.patches.empty() && ground.patches[0].surfaceIndexAt(0.6, 1.0) >= 0,
          "同细格墙体混入后丢失地面局部面");
  bool floor_kept = false;
  for (const auto& point : ground.ground->points) {
    if (std::fabs(point.x - 0.6F) < 1e-5F && std::fabs(point.y - 1.0F) < 1e-5F &&
        std::fabs(point.z) < 1e-5F) {
      floor_kept = true;
      break;
    }
  }
  require(floor_kept, "墙脚同细格的真实地面被整体混层丢弃");
  const Costmap map = buildLocalCostmap(points, ground, options);
  int row = 0;
  int col = 0;
  map.worldToCell(0.6, 1.0, row, col);
  const std::size_t id = static_cast<std::size_t>(map.index(row, col));
  require(std::isfinite(map.ground_z[id]) && (map.layer_mask[id] & layerBit(1)) != 0 &&
              map.body_points->size() > 0,
          "同细格墙体未与地面分别保留为支撑和致命实体");
}

void testSingleLowSeedWithAdjacentRoadRejectsCrawlingHighLayer() {
  auto points = makeCloud();
  // 两侧为密集低层道路；中间带故意移除低层，只保留逐格升高的实体带。
  // 末格额外给一个真实低层RANSAC点，模拟墙脚/道路边的稀疏低层观测。
  for (int xi = 0; xi < 60; ++xi) {
    const double x = static_cast<double>(xi) * 0.1;
    for (int yi = 0; yi < 60; ++yi) {
      const double y = static_cast<double>(yi) * 0.1;
      if (x < 5.2 && y >= 2.0 && y < 2.4) continue;
      addPoint(points, x, y, 0.0);
    }
  }
  for (int column = 0; column <= 12; ++column) {
    const double x0 = static_cast<double>(column) * 0.4;
    const double z = static_cast<double>(column) * 0.05;
    for (int xi = 0; xi < 4; ++xi) {
      const double x = x0 + 0.05 + static_cast<double>(xi) * 0.1;
      for (int yi = 0; yi < 4; ++yi) {
        addPoint(points, x, 2.05 + static_cast<double>(yi) * 0.1, z);
      }
    }
  }
  addPoint(points, 4.95, 2.15, 0.0);
  auto options = testOptions();
  options.ground.voxel_xy = 6.0;
  options.ground.cluster_tolerance = 0.4;
  options.ground.inlier_threshold = 0.12;
  options.ground.classification_threshold = 0.06;
  options.ground.max_rms = 0.08;
  const GroundResult ground = fitLocalGround(points, options.ground);
  require(ground.patches.size() == 1 && ground.patches[0].plane.valid,
          "低层道路未建立可靠粗面");
  const auto& patch = ground.patches[0];
  const int target_surface = patch.surfaceIndexAt(4.95, 2.15);
  require(target_surface < 0 ||
              std::fabs(patch.height(4.95, 2.15, target_surface)) <=
                  options.ground.classification_threshold,
          "高层渐进带跨越相邻低层道路后错误占据低层单点格：面="+
              std::to_string(target_surface)+"，高度="+
              std::to_string(patch.height(4.95, 2.15, target_surface))+"，粗面="+
              std::to_string(patch.plane.height(4.95, 2.15)));
  bool low_kept = false;
  bool high_became_ground = false;
  for (const auto& point : ground.ground->points) {
    if (std::fabs(point.x - 4.95F) < 1e-5F && std::fabs(point.y - 2.15F) < 1e-5F &&
        std::fabs(point.z) < 1e-5F) {
      low_kept = true;
    }
    if (point.x >= 4.8F && point.x < 5.2F && point.y >= 2.0F && point.y < 2.4F &&
        point.z > 0.4F) {
      high_became_ground = true;
    }
  }
  require(low_kept && !high_became_ground,
          "低层严格点或同格高层实体的分离语义错误");
}

void testWallDoesNotBiasGroundAndClearance() {
  auto points = makeCloud();
  addSurface(points, 0.0, 3.0, 0.0, 2.0, 0.1, 0.0, 0.0, 0.0);
  for (double y = 0.0; y <= 2.0; y += 0.1) {
    for (double z = 0.4; z <= 1.8; z += 0.1) addPoint(points, 1.5, y, z);
  }
  addPoint(points, 2.5, 1.0, 2.2);
  const auto options = testOptions();
  const GroundResult ground = fitLocalGround(points, options.ground);
  const Costmap map = buildLocalCostmap(points, ground, options);
  require(std::fabs(map.groundAt(1.1, 1.0)) < 0.03,
          "墙体污染了局部地面拟合");

  int wall_row = 0;
  int wall_col = 0;
  map.worldToCell(1.5, 1.0, wall_row, wall_col);
  require(map.isLethal(wall_row, wall_col), "墙体未进入致命层");
  int high_row = 0;
  int high_col = 0;
  map.worldToCell(2.5, 1.0, high_row, high_col);
  require(!map.isLethal(high_row, high_col), "高于车辆净空的点被误判致命");
}

struct CompletionFixture {
  CloudPtr cloud = makeCloud();
  GroundResult ground = onePlaneGround(4.0,0.3,0.1,0.2);
  PipelineOptions options = testOptions();
};

CompletionFixture completionFixture(const std::vector<std::array<int,2>>& holes) {
  CompletionFixture fixture;
  fixture.options.ground.voxel_xy = 4.0;
  fixture.options.ground.support_radius = 0.05;
  addPoint(fixture.cloud,0.0,0.0,0.2);
  addPoint(fixture.cloud,4.0,4.0,1.8);
  for (int row = 1; row <= 20; ++row) for (int col = 1; col <= 20; ++col) {
    if (std::find(holes.begin(),holes.end(),std::array<int,2>{row,col}) != holes.end()) continue;
    const double x = col * 0.2 - 0.1,y = row * 0.2 - 0.1;
    const double z = fixture.ground.patches[0].plane.height(x,y);
    addPoint(fixture.cloud,x,y,z);addPoint(fixture.ground.ground,x,y,z);
  }
  return fixture;
}

const PipelineStageRecord& refinementStage(const Costmap& map, const std::string& stage) {
  const auto found = std::find_if(map.refinement_stages.begin(), map.refinement_stages.end(),
      [&](const PipelineStageRecord& record) { return record.stage == stage; });
  require(found != map.refinement_stages.end(), "缺少审核阶段记录：" + stage);
  return *found;
}

std::size_t stageMetric(const PipelineStageRecord& record, const std::string& name) {
  const auto found = std::find_if(record.metrics.begin(), record.metrics.end(),
      [&](const auto& metric) { return metric.first == name; });
  require(found != record.metrics.end(), "阶段记录缺少统计项：" + name);
  return found->second;
}

void testNormalizationAndGhostRemovalSwitches() {
  auto normalized_cloud = makeCloud();
  GroundResult normalized_ground = supportedFlatGround(normalized_cloud, 6.0);
  for (int i = 0; i < 3; ++i) {
    addObstacleObservation(normalized_cloud, normalized_ground, 1.05, 1.05, -0.08);
  }
  PipelineOptions options;
  options.enable_ground_ghost_removal = false;
  const Costmap normalized = buildLocalCostmap(normalized_cloud, normalized_ground, options);
  require(normalized.normalized_ground_points->size() == 3 &&
              normalized.removed_ghost_points->empty() && normalized.unclassified_points->empty(),
          "关闭残影移除后改变了独立的近地归一行为");
  require(normalized.refinement_stages.size() == 4 &&
              normalized.refinement_stages[0].stage == "classification" &&
              normalized.refinement_stages[1].stage == "normalization" &&
              normalized.refinement_stages[2].stage == "ghost_removal" &&
              normalized.refinement_stages[3].stage == "completion",
          "代价地图审核必须输出四个顺序明确的阶段记录");
  const auto& normalize_stage = refinementStage(normalized, "normalization");
  require(!normalize_stage.skipped && normalize_stage.input_kind == "points" &&
              normalize_stage.output_kind == "points" && normalize_stage.input_count == 3 &&
              normalize_stage.output_count == 3 && normalize_stage.elapsed_ms >= 0 &&
              stageMetric(normalize_stage, "candidate_components") == 1 &&
              stageMetric(normalize_stage, "accepted_components") == 1 &&
              stageMetric(normalize_stage, "accepted_cells") == 1 &&
              stageMetric(normalize_stage, "accepted_points") == 3,
          "近地归一阶段的耗时、输入输出或通过数量不正确");
  require(refinementStage(normalized, "ghost_removal").skipped,
          "关闭残影开关时必须明确记录为跳过");

  options.enable_ground_normalization = false;
  const Costmap retained = buildLocalCostmap(normalized_cloud, normalized_ground, options);
  require(retained.normalized_ground_points->empty() && retained.removed_ghost_points->empty() &&
              retained.unclassified_points->size() == 3,
          "同时关闭归一和残影移除后，待定点没有按原始证据保留");
  require(refinementStage(retained, "normalization").skipped &&
              refinementStage(retained, "ghost_removal").skipped,
          "关闭的审核阶段没有在结果中明确标记跳过");

  auto ghost_cloud = makeCloud();
  GroundResult ghost_ground = supportedFlatGround(ghost_cloud, 6.0);
  addObstacleObservation(ghost_cloud, ghost_ground, 1.05, 1.05, -0.14);
  options.enable_ground_ghost_removal = true;
  const Costmap removed = buildLocalCostmap(ghost_cloud, ghost_ground, options);
  require(removed.normalized_ground_points->empty() && removed.removed_ghost_points->size() == 1 &&
              removed.unclassified_points->empty(),
          "单独启用残影移除时没有移除严格审核通过的小残影");
  const auto& ghost_stage = refinementStage(removed, "ghost_removal");
  require(!ghost_stage.skipped && ghost_stage.input_count == 1 && ghost_stage.output_count == 1 &&
              ghost_stage.elapsed_ms >= 0 && stageMetric(ghost_stage, "candidate_components") == 1 &&
              stageMetric(ghost_stage, "accepted_components") == 1 &&
              stageMetric(ghost_stage, "accepted_cells") == 1 &&
              stageMetric(ghost_stage, "accepted_points") == 1 &&
              refinementStage(removed, "normalization").skipped,
          "残影阶段的通过数量或前序归一拒绝原因统计错误");

  options.enable_ground_ghost_removal = false;
  options.enable_ground_normalization = true;
  options.normalize_max_depth = 0.05;
  const Costmap tightened = buildLocalCostmap(normalized_cloud, normalized_ground, options);
  require(tightened.normalized_ground_points->empty() &&
              tightened.unclassified_points->size() == 3 &&
              stageMetric(refinementStage(tightened, "normalization"), "rejected_height") == 1,
          "收紧近地深度后不应归一越界观测，拒绝原因须唯一计数");
}

void testSmallHoleCompletionKeepsMeasuredEvidence() {
  const std::vector<std::array<int,2>> holes{{9,9},{9,10},{10,9},{10,10}};
  auto fixture = completionFixture(holes);
  // 该保留实测点原先落入residual分支，被跳过后留下纯未知；无须新拟合或扩大半径。
  const double px = 1.71,py = 1.70;
  const double pz = fixture.ground.patches[0].plane.height(px,py) + 0.005;
  addPoint(fixture.cloud,px,py,pz);addPoint(fixture.ground.obstacles,px,py,pz);
  fixture.options.enable_ground_completion = false;
  const auto baseline = buildLocalCostmap(fixture.cloud,fixture.ground,fixture.options);
  require(refinementStage(baseline, "completion").skipped,
          "关闭补全时必须明确记录阶段已跳过");
  fixture.options.enable_ground_completion = true;
  const auto completed = buildLocalCostmap(fixture.cloud,fixture.ground,fixture.options);
  require(completed.ground_completions.size() == holes.size(), "可靠坡面围住的小孔未完成逐格审核");
  const auto& completion_stage = refinementStage(completed, "completion");
  require(!completion_stage.skipped && completion_stage.input_kind == "cells" &&
              completion_stage.output_kind == "cells" && completion_stage.elapsed_ms >= 0 &&
              stageMetric(completion_stage, "candidate_components") >= 1 &&
              stageMetric(completion_stage, "accepted_components") == 1 &&
              stageMetric(completion_stage, "accepted_cells") == holes.size() &&
              stageMetric(completion_stage, "recovered_cells") == 1 &&
              stageMetric(completion_stage, "inferred_cells") == holes.size() - 1,
          "补全阶段没有区分真实点回收、无点推断和独立计数");
  int recovered = 0,inferred = 0;
  for (const auto& evidence : completed.ground_completions) {
    const int id = evidence.index;
    require(baseline.region[id] == 5 && std::isnan(baseline.ground_z[id]) &&
                std::isnan(baseline.ceiling_z[id]) && completed.region[id] == 0 &&
                completed.lethal[id] == 0 && evidence.clearance_inferred,
            "补全只能改原始纯未知，并须明确推断净空来源");
    double x = 0.0,y = 0.0;completed.cellToWorld(id / completed.cols,id % completed.cols,x,y);
    require(std::fabs(completed.ground_z[id] - fixture.ground.patches[0].plane.height(x,y)) < 1e-6,
            "坡面补全被压平或把邻边真实高差错误当成台阶");
    for (int source : evidence.source_cells) {
      require(std::isfinite(baseline.ground_z[source]) && baseline.occupied[source] == 0,
              "补全格被循环用作新的支撑证据");
    }
    if (evidence.kind == 1) {
      ++recovered;
      require(completed.ground_patch[id] == 0 && evidence.source_patch == 0 &&
                  std::fabs(evidence.observed_point[0] - px) < 1e-5 &&
                  evidence.max_support_distance <= fixture.options.ground.support_radius,
              "真实近地点恢复丢失观测和来源面，或越过原支撑半径");
    } else {
      ++inferred;
      require(evidence.kind == 2 && completed.ground_patch[id] == -1 &&
                  completed.ground_surface[id] == -1 && std::isnan(evidence.observed_point[0]),
              "纯孔洞推断伪造了真实地面点来源");
    }
  }
  require(recovered == 1 && inferred == 3,"未先恢复真实点，再标记余下无点孔洞");
  for (std::size_t id = 0; id < baseline.ground_z.size(); ++id) {
    if (std::isfinite(baseline.ground_z[id])) {
      require(baseline.ground_z[id] == completed.ground_z[id] &&
                  baseline.ground_patch[id] == completed.ground_patch[id] &&
                  baseline.region[id] == completed.region[id],"补全改动了原有限实测高程或分类");
    }
    require(baseline.occupied[id] == completed.occupied[id] &&
                baseline.unclassified[id] == completed.unclassified[id],"补全移除了实体或待定层");
  }
  fixture.options.enable_ground_completion = false;
  const auto disabled = buildLocalCostmap(fixture.cloud,fixture.ground,fixture.options);
  require(disabled.ground_completions.empty() && disabled.region == baseline.region &&
              disabled.lethal == baseline.lethal && disabled.layer_mask == baseline.layer_mask &&
              disabled.ground_patch == baseline.ground_patch,
          "关闭补全开关后未恢复原始代价地图");

  fixture.options.enable_ground_completion = true;
  fixture.options.completion_max_cells = 3;
  const auto restricted = buildLocalCostmap(fixture.cloud,fixture.ground,fixture.options);
  require(restricted.ground_completions.empty() &&
              stageMetric(refinementStage(restricted, "completion"), "rejected_size") >= 1,
          "收紧最大补全格数后仍补全了超限孔洞，或拒绝原因统计不正确");
}

void testSmallHoleCompletionRejectsUnreliableRegions() {
  const std::vector<std::array<int,2>> holes{{9,9},{9,10},{10,9},{10,10}};
  const auto rejected = [](CompletionFixture& fixture,const std::string& message) {
    const auto map = buildLocalCostmap(fixture.cloud,fixture.ground,fixture.options);
    require(map.ground_completions.empty(),message);
  };
  auto external = holes;
  for (int i = 1; i <= 8; ++i) external.push_back({i,i});
  auto fixture = completionFixture(external);
  rejected(fixture,"8邻域斜连到外缘的未知区域被补全");
  std::vector<std::array<int,2>> large;
  for (int row = 8; row <= 10; ++row) for (int col = 8; col <= 11; ++col) large.push_back({row,col});
  fixture = completionFixture(large);
  rejected(fixture,"大孔被拆成小块或通过循环生长绕过9格上限");
  std::vector<std::array<int,2>> long_hole;
  for (int col = 7; col <= 12; ++col) long_hole.push_back({9,col});
  fixture = completionFixture(long_hole);
  rejected(fixture,"少于9格但跨度超过1米的缺口被放行");
  fixture = completionFixture(holes);
  const double wall_x = 1.7,wall_y = 1.5;
  const double wall_z = fixture.ground.patches[0].plane.height(wall_x,wall_y) + 0.5;
  addPoint(fixture.cloud,wall_x,wall_y,wall_z);addPoint(fixture.ground.obstacles,wall_x,wall_y,wall_z);
  rejected(fixture,"接触真实墙体的缺口被放行");
  for (double step : {0.5,0.1}) {
    fixture = completionFixture({{9,10},{9,11},{10,10},{10,11}});
    LocalPlane patch = fixture.ground.patches[0];
    fixture.ground.patches.clear();fixture.options.ground.voxel_xy = 2.0;
    for (int row = 0; row < 2; ++row) for (int col = 0; col < 2; ++col) {
      auto tile = patch;tile.x = col * 2.0;tile.y = row * 2.0;tile.size = 2.0;
      if (col == 1) tile.plane.c += step;
      fixture.ground.patches.push_back(tile);
    }
    for (auto& point : fixture.ground.ground->points) if (point.x >= 2.0F) point.z += static_cast<float>(step);
    rejected(fixture,"不同道路或同一道路分量中预测冲突的边界被合并放行");
  }
  fixture = completionFixture(holes);
  const double x = 1.76,y = 1.70,z = fixture.ground.patches[0].plane.height(x,y);
  addPoint(fixture.cloud,x,y,z);addPoint(fixture.ground.obstacles,x,y,z);
  rejected(fixture,"有保留实测点但超出原支撑半径的格被冒充无点孔洞推断");
}

void testNoGroundAndUnknownGap() {
  auto vertical = makeCloud();
  for (double y = 0.0; y <= 2.0; y += 0.1) {
    for (double z = 0.0; z <= 2.0; z += 0.1) addPoint(vertical, 0.0, y, z);
  }
  const auto options = testOptions();
  const GroundResult no_ground = fitLocalGround(vertical, options.ground);
  const Costmap no_ground_map = buildLocalCostmap(vertical, no_ground, options);
  require(!no_ground_map.isFree(0, 0), "无地面时出现可通行格");
  require(no_ground.obstacles->size() == vertical->size(),
          "无效局部块未保留调试拒绝点");
  require(no_ground.relative->size() == no_ground.obstacles->size(),
          "拒绝点未保留与原始点对应的相对高度占位");

  auto points = makeCloud();
  for (double x = 0.0; x <= 4.0; x += 0.1) {
    if (x > 1.35 && x < 2.65) continue;
    for (double y = 0.0; y <= 2.0; y += 0.1) addPoint(points, x, y, 0.0);
  }
  const GroundResult ground = fitLocalGround(points, options.ground);
  const Costmap map = buildLocalCostmap(points, ground, options);
  require(!std::isfinite(map.groundAt(2.0, 1.0)),
          "无支撑空洞被填为地面");
}

}  // namespace

int main() {
  try {
    testFlatGround();
    testDefaultPipelineSafetyOptions();
    testSmallHoleCompletionKeepsMeasuredEvidence();
    testSmallHoleCompletionRejectsUnreliableRegions();
    testIsolatedNoiseFilter();
    testSharedPreprocessingStagesAndNoiseSwitch();
    testLowObstacleIsNotGround();
    testObstacleUsesNeighbourPlaneWithoutMakingGroundFree();
    testObstacleWithoutReferenceStaysUnclassified();
    testDirectReferenceUsesPointHeight();
    testNegativeRelativePointStaysUnknown();
    testDefaultNearGroundGhostIsRemovedWithoutChangingGround();
    testNormalizationAndGhostRemovalSwitches();
    testGhostAllowsFourVotesAndKeepsHighLayer();
    testSmallNearGroundPendingIsNormalized();
    testSmallNearGroundPendingNeedsSupportAndSizeLimit();
    testNearGroundNormalizationKeepsLowAndHighEntities();
    testLargePendingComponentCannotBePartiallyNormalized();
    testPureUnknownIsNotOccupied();
    testHighEntityKeepsReliableGroundTraversable();
    testPendingAndAcceptedLayersRespectMinimumPoints();
    testClearlyNearestRoadReferenceWins();
    testDiscontinuousCrossPatchReferenceStaysPending();
    testMissingLocalPatchUsesConsistentNeighbourReference();
    testDistantStepDoesNotVetoNearestRoadReference();
    testWallBeyondOneMetreUsesRoadReferenceWithoutGroundSupport();
    testContinuousSlopeUsesPointHeightWithinRoadComponent();
    testEquidistantDisconnectedRoadsStayPending();
    testCoexistingObstacleLayers();
    testCoverageRejectsLocalNoise();
    testLowerPercentileRecoversWallContaminatedGround();
    testContinuousLocalSurfaceGrowthKeepsSafetyBands();
    testZeroGroundSupportRadiusKeepsOnlyExactCellEvidence();
    testContinuousUphillGrowsBeyondCoarsePlane();
    testAreaRaisedStepIsNotGrownAsGround();
    testLocalSurfaceDoesNotBiasSymmetricFlatNoise();
    testLocalSurfaceExtrapolatesToWallReference();
    testSparseCoarseSeedPreservesSourceAndSupportRadius();
    testEmptyMapKeepsGroundSourceArraysAligned();
    testLocalSurfaceSourceSupportsInvalidTargetFineCell();
    testFineBoundaryKeepsGroundDespiteCoarseConflict();
    testFineBoundaryRejectsActualStep();
    testSparseRansacSeedsSurviveWithoutFineSurface();
    testLowestReliableClusterWins();
    testSeparatedLayersChooseLowerPlane();
    testInflationSwitch();
    testLocalHeightAndSlope();
    testSparseTwentyDegreeSlopeKeepsOneLocalLayer();
    testFlatToTwentyDegreeBreakKeepsContinuousGround();
    testAreaLoweredPitRemainsBlocked();
    testWallAndFloorInOneFineCellKeepSeparateLayers();
    testSingleLowSeedWithAdjacentRoadRejectsCrawlingHighLayer();
    testWallDoesNotBiasGroundAndClearance();
    testNoGroundAndUnknownGap();
  } catch (const std::exception& error) {
    std::cerr << "地面代价图合成测试失败: " << error.what() << '\n';
    return 1;
  }
  std::cout << "地面代价图合成测试通过\n";
  return 0;
}
