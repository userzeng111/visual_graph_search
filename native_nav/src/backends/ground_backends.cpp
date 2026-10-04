#include "pcdnav/backends/ground.hpp"
#include "pcdnav/algorithms/ground.hpp"
#include "pcdnav/algorithms/point_cloud.hpp"
#include "pcdnav/parallel.hpp"

#include <CSF.h>
#include <grid_map_pcl/GridMapPclLoader.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <unordered_map>
#include <utility>
#include <vector>

namespace pcdnav {
namespace {

struct Bounds {
  double min_x = std::numeric_limits<double>::infinity();
  double max_x = -std::numeric_limits<double>::infinity();
  double min_y = std::numeric_limits<double>::infinity();
  double max_y = -std::numeric_limits<double>::infinity();
  bool valid = false;
};

bool finitePoint(const PointT& point) {
  return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
}

Bounds cloudBounds(const CloudPtr& cloud) {
  Bounds bounds;
  if (!cloud) return bounds;
  for (const PointT& point : cloud->points) {
    if (!finitePoint(point)) continue;
    bounds.min_x = std::min(bounds.min_x, static_cast<double>(point.x));
    bounds.max_x = std::max(bounds.max_x, static_cast<double>(point.x));
    bounds.min_y = std::min(bounds.min_y, static_cast<double>(point.y));
    bounds.max_y = std::max(bounds.max_y, static_cast<double>(point.y));
    bounds.valid = true;
  }
  return bounds;
}

std::shared_ptr<TerrainRaster> makeTerrain(const CloudPtr& cloud, double resolution) {
  if (!std::isfinite(resolution) || resolution <= 0.0) {
    throw std::invalid_argument("外部地面模型分辨率无效");
  }
  const Bounds bounds = cloudBounds(cloud);
  if (!bounds.valid) return {};
  auto terrain = std::make_shared<TerrainRaster>();
  terrain->resolution = resolution;
  // 与 CostmapAdapter 的地图几何严格相同，避免后端切换出现半格偏移。
  terrain->origin_x = bounds.min_x - resolution;
  terrain->origin_y = bounds.min_y - resolution;
  const double cols = std::ceil((bounds.max_x - terrain->origin_x) / resolution) + 1.0;
  const double rows = std::ceil((bounds.max_y - terrain->origin_y) / resolution) + 1.0;
  if (!std::isfinite(cols) || !std::isfinite(rows) || cols < 1.0 || rows < 1.0 ||
      cols * rows > 100000000.0) {
    throw std::runtime_error("外部地面模型范围过大，请增大分辨率");
  }
  terrain->cols = static_cast<int>(cols);
  terrain->rows = static_cast<int>(rows);
  const std::size_t count = static_cast<std::size_t>(terrain->rows) *
                            static_cast<std::size_t>(terrain->cols);
  terrain->height.assign(count, missingHeight);
  terrain->observed.assign(count, 0);
  return terrain;
}

int terrainCell(const TerrainRaster& terrain, double x, double y) {
  const int col = static_cast<int>(std::floor((x - terrain.origin_x) / terrain.resolution));
  const int row = static_cast<int>(std::floor((y - terrain.origin_y) / terrain.resolution));
  if (row < 0 || col < 0 || row >= terrain.rows || col >= terrain.cols) return -1;
  return row * terrain.cols + col;
}

void terrainCellCenter(const TerrainRaster& terrain, int row, int col, double& x, double& y) {
  x = terrain.origin_x + (static_cast<double>(col) + .5) * terrain.resolution;
  y = terrain.origin_y + (static_cast<double>(row) + .5) * terrain.resolution;
}

// 仅审核外部模型的局部连续支撑与方向；不调用或模拟本项目的 RANSAC 局部面。
std::vector<uint8_t> supportedModelCells(const TerrainRaster& terrain,
                                         const GroundOptions& options,
                                         int requested_threads) {
  const std::size_t count = terrain.height.size();
  std::vector<uint8_t> accepted(count, 0);
#ifdef _OPENMP
  const int thread_count = processingThreadCount(requested_threads);
#pragma omp parallel for schedule(static) num_threads(thread_count) if(thread_count > 1)
#else
  (void)requested_threads;
#endif
  for (int row = 0; row < terrain.rows; ++row) {
    for (int col = 0; col < terrain.cols; ++col) {
      const int id = row * terrain.cols + col;
      const double height = terrain.height[static_cast<std::size_t>(id)];
      if (!std::isfinite(height)) continue;
      int neighbours = 0;
      double xx = 0.0, xy = 0.0, yy = 0.0, xz = 0.0, yz = 0.0;
      for (int dr = -1; dr <= 1; ++dr) for (int dc = -1; dc <= 1; ++dc) {
        if (dr == 0 && dc == 0) continue;
        const int rr = row + dr, cc = col + dc;
        if (rr < 0 || cc < 0 || rr >= terrain.rows || cc >= terrain.cols) continue;
        const double other = terrain.height[static_cast<std::size_t>(rr * terrain.cols + cc)];
        if (!std::isfinite(other) || std::fabs(other - height) > options.max_step) continue;
        ++neighbours;
        const double dx = static_cast<double>(dc) * terrain.resolution;
        const double dy = static_cast<double>(dr) * terrain.resolution;
        const double dz = other - height;
        // 对外部模型相邻差分解2×2法方程，不重拟合任何原始点云。
        xx += dx * dx; xy += dx * dy; yy += dy * dy;
        xz += dx * dz; yz += dy * dz;
      }
      // 墙在XY上常为一条窄线，通常只有两个连续邻点；至少三点才形成局部面支撑。
      if (neighbours < 3) continue;
      const double determinant = xx * yy - xy * xy;
      if (determinant <= 1e-12) continue;
      const double slope_x = (yy * xz - xy * yz) / determinant;
      const double slope_y = (xx * yz - xy * xz) / determinant;
      const double normal_z = 1.0 / std::sqrt(1.0 + slope_x * slope_x + slope_y * slope_y);
      if (normal_z >= options.min_normal_z) accepted[static_cast<std::size_t>(id)] = 1;
    }
  }
  return accepted;
}

void classifyFromNativeModel(const CloudPtr& cloud, GroundResult& result,
                             const std::vector<uint8_t>& native_ground,
                             const std::vector<uint8_t>& supported,
                             bool require_height_match, double height_tolerance) {
  if (!result.terrain) throw std::runtime_error("外部地面后端没有返回地形模型");
  TerrainRaster& terrain = *result.terrain;
  if (native_ground.size() != cloud->size() || supported.size() != terrain.height.size()) {
    throw std::runtime_error("外部地面后端分类索引尺寸无效");
  }
  result.ground->clear();
  result.obstacles->clear();
  result.relative->clear();
  result.ground->reserve(cloud->size() / 2U);
  result.obstacles->reserve(cloud->size() / 2U);
  result.relative->reserve(cloud->size() / 2U);
  for (std::size_t index = 0; index < cloud->size(); ++index) {
    const PointT& point = cloud->points[index];
    bool selected = false;
    double model_height = missingHeight;
    int cell = -1;
    if (finitePoint(point)) {
      cell = terrainCell(terrain, point.x, point.y);
      if (cell >= 0) model_height = terrain.height[static_cast<std::size_t>(cell)];
    }
    if (native_ground[index] != 0 && cell >= 0) {
      if (supported[static_cast<std::size_t>(cell)] != 0) {
        selected = std::isfinite(model_height) &&
                   (!require_height_match || std::fabs(static_cast<double>(point.z) - model_height) <= height_tolerance);
        if (selected) terrain.observed[static_cast<std::size_t>(cell)] = 1;
      }
    }
    if (selected) {
      result.ground->push_back(point);
    } else {
      result.obstacles->push_back(point);
      PointT relative = point;
      relative.z = std::isfinite(model_height)
          ? static_cast<float>(static_cast<double>(point.z) - model_height)
          : std::numeric_limits<float>::quiet_NaN();
      result.relative->push_back(relative);
    }
  }
}

GroundResult extractGridMapGround(const CloudPtr& cloud, const PipelineOptions& options) {
  if (!std::isfinite(options.grid_cluster_tolerance) || options.grid_cluster_tolerance <= 0.0 ||
      options.grid_min_cluster_points < 1) {
    throw std::invalid_argument("grid_map 地面参数无效");
  }
  GroundResult result;
  result.backend_id = "grid_map";
  result.backend_label = "grid_map 栅格聚类高程";
  result.backend_revision = "cdd0ea25724723302fa7c1a2e30e3fb8b0a578f4";
  if (!cloud || cloud->empty()) return result;
  result.terrain = makeTerrain(cloud, options.resolution);
  if (!result.terrain) return result;

  grid_map::GridMapPclLoader loader;
  grid_map::grid_map_pcl::NativeParameters parameters;
  parameters.resolution = options.resolution;
  parameters.cluster_tolerance = options.grid_cluster_tolerance;
  parameters.cluster_min_points = static_cast<unsigned int>(options.grid_min_cluster_points);
  parameters.min_points_per_cell = static_cast<unsigned int>(options.grid_min_cluster_points);
  parameters.num_threads = 1;
  loader.setParameters(parameters);
  loader.setInputCloud(cloud);
  loader.preProcessInputCloud();
  // 上游 loader 仍负责分发、欧氏聚类和高程选择；几何改为当前代价图几何，
  // 使其输出格心、边界与 TerrainRaster 完全一致。
  auto& terrain = *result.terrain;
  const grid_map::Length length(terrain.cols * terrain.resolution,
                                terrain.rows * terrain.resolution);
  const grid_map::Position position(terrain.origin_x + length.x() * .5,
                                    terrain.origin_y + length.y() * .5);
  loader.getWorkingGridMap().setGeometry(length, terrain.resolution, position);
  loader.addLayerFromInputCloud("elevation");

  result.model_points->reserve(terrain.height.size() / 2U);
  std::vector<uint8_t> cluster_evidence(terrain.height.size(), 0);
  const auto& selected_clusters = loader.getSelectedClusterEvidence();
  const double max_vertical_span = std::max(options.ground.inlier_threshold * 2.0,
                                            options.grid_cluster_tolerance);
  for (int row = 0; row < terrain.rows; ++row) for (int col = 0; col < terrain.cols; ++col) {
    double x = 0.0, y = 0.0;
    terrainCellCenter(terrain, row, col, x, y);
    grid_map::Index index;
    if (!loader.getGridMap().getIndex(grid_map::Position(x, y), index)) continue;
    const float height = loader.getGridMap().at("elevation", index);
    if (!std::isfinite(height)) continue;
    const std::size_t cell = static_cast<std::size_t>(row * terrain.cols + col);
    terrain.height[cell] = height;
    const auto& evidence = selected_clusters[static_cast<std::size_t>(index.x())]
                                            [static_cast<std::size_t>(index.y())];
    const double vertical_span = static_cast<double>(evidence.max_height) - evidence.min_height;
    // 长竖向簇不能切出均值附近的薄片冒充地面。局部模型还需有二维连续支撑；
    // 当用户允许每簇一个点时，由邻格高程审核稀疏平面，不在这里重复提高点数门槛。
    if (evidence.valid && std::isfinite(vertical_span) && vertical_span <= max_vertical_span) {
      cluster_evidence[cell] = 1;
    }
    const PointT model(static_cast<float>(x), static_cast<float>(y), height);
    result.model_points->push_back(model);
    result.candidates->push_back(model);
  }
  const std::vector<uint8_t> supported = supportedModelCells(
      terrain, options.ground, options.processing_threads);
  std::vector<uint8_t> lowest_cluster(cloud->size(), 0);
  for (std::size_t index = 0; index < cloud->size(); ++index) {
    const PointT& point = cloud->points[index];
    if (!finitePoint(point)) continue;
    const int cell = terrainCell(terrain, point.x, point.y);
    if (cell < 0) continue;
    const double height = terrain.height[static_cast<std::size_t>(cell)];
    if (cluster_evidence[static_cast<std::size_t>(cell)] != 0 && std::isfinite(height) &&
        std::fabs(static_cast<double>(point.z) - height) <= options.ground.classification_threshold) {
      lowest_cluster[index] = 1;
    }
  }
  classifyFromNativeModel(cloud, result, lowest_cluster, supported, true,
                          options.ground.classification_threshold);
  return result;
}

std::uint64_t clothKey(std::int64_t x, std::int64_t y) {
  const auto ux = static_cast<std::uint64_t>(x);
  const auto uy = static_cast<std::uint64_t>(y);
  return (ux << 32U) | (uy & 0xffffffffULL);
}

bool sampleCsfCloth(const std::unordered_map<std::uint64_t, double>& heights,
                    double origin_x, double origin_y, double resolution,
                    double x, double y, double& height) {
  const double u = (x - origin_x) / resolution;
  const double v = (y - origin_y) / resolution;
  if (!std::isfinite(u) || !std::isfinite(v) || u < 0.0 || v < 0.0 ||
      u > static_cast<double>(std::numeric_limits<std::int32_t>::max() - 1) ||
      v > static_cast<double>(std::numeric_limits<std::int32_t>::max() - 1)) {
    return false;
  }
  const auto col0 = static_cast<std::int64_t>(std::floor(u));
  const auto row0 = static_cast<std::int64_t>(std::floor(v));
  const double du = u - static_cast<double>(col0);
  const double dv = v - static_cast<double>(row0);
  const auto h00 = heights.find(clothKey(col0, row0));
  const auto h10 = heights.find(clothKey(col0 + 1, row0));
  const auto h01 = heights.find(clothKey(col0, row0 + 1));
  const auto h11 = heights.find(clothKey(col0 + 1, row0 + 1));
  if (h00 == heights.end() || h10 == heights.end() || h01 == heights.end() || h11 == heights.end()) {
    return false;
  }
  // 与 CSF c2cdist 相同的四节点双线性模型，恢复内部 -Z 变换后即为地图绝对 Z。
  height = h00->second * (1.0 - du) * (1.0 - dv) +
           h01->second * (1.0 - du) * dv +
           h11->second * du * dv + h10->second * du * (1.0 - dv);
  return std::isfinite(height);
}

GroundResult extractCsfGround(const CloudPtr& cloud, const PipelineOptions& options) {
  if (!std::isfinite(options.csf_resolution) || options.csf_resolution <= 0.0 ||
      !std::isfinite(options.csf_threshold) || options.csf_threshold <= 0.0 ||
      options.csf_rigidness < 1 || options.csf_rigidness > 3 || options.csf_iterations < 1) {
    throw std::invalid_argument("CSF 地面参数无效");
  }
  GroundResult result;
  result.backend_id = "csf";
  result.backend_label = "CSF 布料模拟地面分离";
  result.backend_revision = "d5952dade8011136a40544d78d970c8c959a10ba";
  if (!cloud || cloud->empty()) return result;
  result.terrain = makeTerrain(cloud, options.resolution);
  const Bounds bounds = cloudBounds(cloud);
  if (!result.terrain || !bounds.valid) return result;

  // CSF 上游按 cloth_resolution 覆盖整个 XY 范围并额外加两圈边界粒子。
  // 不静默粗化分辨率，超限时要求用户显式增大参数或选择离线 ROI。
  const double particles_x_raw = std::floor(
      (bounds.max_x - bounds.min_x) / options.csf_resolution) + 4.0;
  const double particles_y_raw = std::floor(
      (bounds.max_y - bounds.min_y) / options.csf_resolution) + 4.0;
  if (!std::isfinite(particles_x_raw) || !std::isfinite(particles_y_raw) ||
      particles_x_raw < 1.0 || particles_y_raw < 1.0 ||
      particles_x_raw > 1000000.0 || particles_y_raw > 1000000.0 ||
      particles_x_raw * particles_y_raw > 1000000.0) {
    throw std::runtime_error("CSF 布料网格过大，请增大 csf_resolution 或选择更小的离线 ROI");
  }

  std::vector<csf::Point> csf_points;
  std::vector<std::size_t> original_indices;
  csf_points.reserve(cloud->size());
  original_indices.reserve(cloud->size());
  for (std::size_t index = 0; index < cloud->size(); ++index) {
    const PointT& point = cloud->points[index];
    if (!finitePoint(point)) continue;
    csf_points.emplace_back(point.x, point.y, point.z);
    original_indices.push_back(index);
  }
  if (csf_points.empty()) return result;

  CSF csf;
  csf.params.cloth_resolution = options.csf_resolution;
  csf.params.class_threshold = options.csf_threshold;
  csf.params.rigidness = options.csf_rigidness;
  csf.params.interations = options.csf_iterations;
  csf.params.bSloopSmooth = options.csf_slope_smoothing;
  csf.setProcessingThreads(processingThreadCount(options.processing_threads));
  csf.setPointCloud(std::move(csf_points));
  std::vector<int> ground_indices, non_ground_indices;
  std::vector<double> cloth;
  // 调用上游一次模拟接口：分类与模型使用同一份布料结果，不产生 cloth_nodes.txt。
  csf.do_filtering_with_cloth(ground_indices, non_ground_indices, cloth);
  if (cloth.size() % 3U != 0U) throw std::runtime_error("CSF 布料模型坐标无效");

  std::vector<uint8_t> csf_ground(cloud->size(), 0);
  for (const int index : ground_indices) {
    if (index < 0 || static_cast<std::size_t>(index) >= original_indices.size()) {
      throw std::runtime_error("CSF 返回了越界地面索引");
    }
    csf_ground[original_indices[static_cast<std::size_t>(index)]] = 1;
  }

  // CSF 的布料在地图XY中规则铺设；用原始布料节点在代价图格心采样，不做二次平面拟合。
  const double cloth_origin_x = bounds.min_x - 2.0 * options.csf_resolution;
  const double cloth_origin_y = bounds.min_y - 2.0 * options.csf_resolution;
  std::unordered_map<std::uint64_t, double> cloth_heights;
  cloth_heights.reserve(cloth.size() / 3U);
  for (std::size_t index = 0; index < cloth.size(); index += 3U) {
    const double x = cloth[index], y = cloth[index + 1U], z = cloth[index + 2U];
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) continue;
    const std::int64_t col = static_cast<std::int64_t>(std::llround((x - cloth_origin_x) / options.csf_resolution));
    const std::int64_t row = static_cast<std::int64_t>(std::llround((y - cloth_origin_y) / options.csf_resolution));
    cloth_heights[clothKey(col, row)] = z;
    result.model_points->push_back(PointT(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)));
  }
  auto& terrain = *result.terrain;
#ifdef _OPENMP
  const int thread_count = processingThreadCount(options.processing_threads);
#pragma omp parallel for schedule(static) num_threads(thread_count) if(thread_count > 1)
#endif
  for (int row = 0; row < terrain.rows; ++row) for (int col = 0; col < terrain.cols; ++col) {
    double x = 0.0, y = 0.0;
    terrainCellCenter(terrain, row, col, x, y);
    double height = missingHeight;
    if (!sampleCsfCloth(cloth_heights, cloth_origin_x, cloth_origin_y,
                        options.csf_resolution, x, y, height)) continue;
    terrain.height[static_cast<std::size_t>(row * terrain.cols + col)] = height;
  }
  result.candidates = result.model_points;
  const std::vector<uint8_t> supported = supportedModelCells(
      terrain, options.ground, options.processing_threads);
  classifyFromNativeModel(cloud, result, csf_ground, supported, false, options.csf_threshold);
  return result;
}

}  // namespace

GroundResult extractGround(const CloudPtr& cloud, const PipelineOptions& options) {
  using Clock = std::chrono::steady_clock;
  (void)processingThreadCount(options.processing_threads);
  const auto separation_started = Clock::now();
  GroundResult result;
  if (options.ground_backend == "local") {
    result = fitLocalGround(cloud, options.ground, options.processing_threads);
    result.backend_id = "local";
    result.backend_label = "自实现局部平面";
  } else if (options.ground_backend == "grid_map") {
    result = extractGridMapGround(cloud, options);
  } else if (options.ground_backend == "csf") {
    result = extractCsfGround(cloud, options);
  } else {
    throw std::invalid_argument("未知地面后端：" + options.ground_backend);
  }
  result.separation_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
      Clock::now() - separation_started).count();
  const auto post_noise_started = Clock::now();
  filterNonGroundPoints(result, options);
  result.post_noise_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
      Clock::now() - post_noise_started).count();
  return result;
}

}  // namespace pcdnav
