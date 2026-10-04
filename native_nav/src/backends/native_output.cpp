#include "pcdnav/backends/native_output.hpp"

#include <CSF.h>
#include <grid_map_pcl/GridMapPclLoader.hpp>


#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

namespace pcdnav {
namespace {
constexpr const char* kGridRevision = "cdd0ea25724723302fa7c1a2e30e3fb8b0a578f4";
constexpr const char* kCsfRevision = "d5952dade8011136a40544d78d970c8c959a10ba";
// 两张现有真实离线地图按官方 0.1m 默认值分别约 1453 万、895 万格。
// 上限只拒绝无法安全分配的异常跨度，绝不通过调粗分辨率或裁图改变原生算法结果。
constexpr std::uint64_t kMaxGridCells = 20000000ULL;
constexpr std::uint64_t kMaxCsfParticles = 1000000ULL;

CloudPtr makeCloud() { return CloudPtr(new CloudT()); }

bool finitePoint(const PointT& point) {
  return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
}

void copyRawAndFiniteInput(const CloudPtr& source, NativeOutput& result) {
  if (!source) throw std::invalid_argument("原生算法输入点云为空");
  *result.raw = *source;
  result.raw->is_dense = source->is_dense;
  result.finite_input->reserve(source->size());
  result.finite_source_indices.reserve(source->size());
  for (std::size_t index = 0; index < source->size(); ++index) {
    const PointT& point = source->points[index];
    if (!finitePoint(point)) continue;
    result.finite_input->push_back(point);
    result.finite_source_indices.push_back(static_cast<std::uint64_t>(index));
  }
  result.finite_input->is_dense = true;
  if (result.finite_input->empty()) throw std::invalid_argument("原生算法输入不含有限 XYZ 点");
}

void checkNativeExtent(const CloudPtr& cloud, double resolution, int padding,
                       std::uint64_t maximum_cells, const char* algorithm) {
  if (!std::isfinite(resolution) || resolution <= 0.0) {
    throw std::invalid_argument(std::string(algorithm) + "原生分辨率无效");
  }
  double min_x = std::numeric_limits<double>::infinity();
  double max_x = -std::numeric_limits<double>::infinity();
  double min_y = std::numeric_limits<double>::infinity();
  double max_y = -std::numeric_limits<double>::infinity();
  for (const PointT& point : cloud->points) {
    min_x = std::min(min_x, static_cast<double>(point.x));
    max_x = std::max(max_x, static_cast<double>(point.x));
    min_y = std::min(min_y, static_cast<double>(point.y));
    max_y = std::max(max_y, static_cast<double>(point.y));
  }
  const double cells_x = std::ceil((max_x - min_x) / resolution) + padding;
  const double cells_y = std::ceil((max_y - min_y) / resolution) + padding;
  if (!std::isfinite(cells_x) || !std::isfinite(cells_y) || cells_x < 1.0 || cells_y < 1.0 ||
      cells_x > static_cast<double>(std::numeric_limits<std::uint32_t>::max()) ||
      cells_y > static_cast<double>(std::numeric_limits<std::uint32_t>::max()) ||
      cells_x * cells_y > static_cast<double>(maximum_cells)) {
    throw std::runtime_error(std::string(algorithm) + "原生网格过大，拒绝构建；请先缩小离线地图范围，"
                             "不会自动修改第三方默认参数");
  }
}

NativeOutput buildGridMap(const CloudPtr& raw) {
  NativeOutput result;
  result.backend_id = "grid_map";
  result.backend_label = "grid_map 原生栅格聚类高程";
  result.backend_revision = kGridRevision;
  copyRawAndFiniteInput(raw, result);
  checkNativeExtent(result.finite_input, 0.1, 1, kMaxGridCells, "grid_map");

  // 不传入生产管线参数。此处逐项固定为 grid_map_pcl 官方 YAML 的默认语义。
  grid_map::grid_map_pcl::NativeParameters parameters;
  parameters.num_threads = 4;
  parameters.translation = Eigen::Vector3d::Zero();
  parameters.rpy_intrinsic = Eigen::Vector3d::Zero();
  parameters.remove_outliers = false;
  parameters.downsample = false;
  parameters.outlier_mean_k = 10;
  parameters.outlier_stddev = 1.0;
  parameters.voxel_size = Eigen::Vector3d(0.02, 0.02, 0.02);
  parameters.cluster_tolerance = 0.05;
  parameters.cluster_min_points = 4;
  parameters.cluster_max_points = 1000000;
  parameters.use_max_height = false;
  parameters.resolution = 0.1;
  parameters.min_points_per_cell = 4;
  parameters.max_points_per_cell = 100000;

  grid_map::GridMapPclLoader loader;
  loader.setParameters(parameters);
  loader.setInputCloud(result.finite_input);
  loader.preProcessInputCloud();
  loader.initializeGridMapGeometryFromInputCloud();
  loader.addLayerFromInputCloud("elevation");
  const grid_map::GridMap& map = loader.getGridMap();
  const grid_map::Size size = map.getSize();
  const grid_map::Matrix& elevation = map.get("elevation");
  if (size.x() <= 0 || size.y() <= 0 || elevation.rows() != size.x() || elevation.cols() != size.y()) {
    throw std::runtime_error("grid_map 原生 elevation 矩阵尺寸无效");
  }
  result.grid.available = true;
  result.grid.size_x = size.x();
  result.grid.size_y = size.y();
  result.grid.resolution = map.getResolution();
  result.grid.length_x = map.getLength().x();
  result.grid.length_y = map.getLength().y();
  result.grid.position_x = map.getPosition().x();
  result.grid.position_y = map.getPosition().y();
  result.grid.elevation.assign(elevation.data(), elevation.data() + elevation.size());
  result.model->reserve(result.grid.elevation.size());
  for (int x_index = 0; x_index < size.x(); ++x_index) {
    for (int y_index = 0; y_index < size.y(); ++y_index) {
      const float height = elevation(x_index, y_index);
      if (!std::isfinite(height)) continue;
      grid_map::Position position;
      if (!map.getPosition(grid_map::Index(x_index, y_index), position)) continue;
      result.model->push_back(PointT(static_cast<float>(position.x()),
                                     static_cast<float>(position.y()), height));
    }
  }
  result.model->is_dense = true;
  return result;
}

NativeOutput buildCsf(const CloudPtr& raw) {
  NativeOutput result;
  result.backend_id = "csf";
  result.backend_label = "CSF 原生布料模拟";
  result.backend_revision = kCsfRevision;
  copyRawAndFiniteInput(raw, result);
  checkNativeExtent(result.finite_input, 1.0, 4, kMaxCsfParticles, "CSF");

  std::vector<csf::Point> points;
  points.reserve(result.finite_input->size());
  for (const PointT& point : result.finite_input->points) points.emplace_back(point.x, point.y, point.z);
  CSF csf;
  // 保持 CSF 构造函数默认参数，不注入生产管线的 CSF 参数。
  csf.setPointCloud(points);
  std::vector<int> ground_indices;
  std::vector<int> off_ground_indices;
  std::vector<double> cloth;
  csf.do_filtering_with_cloth(ground_indices, off_ground_indices, cloth);
  if (cloth.size() % 3U != 0U) throw std::runtime_error("CSF 原生布料坐标数量无效");
  result.cloth_coordinates = cloth;
  result.csf_time_step = csf.params.time_step;
  result.csf_slope_smoothing = csf.params.bSloopSmooth;
  result.csf_class_threshold = csf.params.class_threshold;
  result.csf_cloth_resolution = csf.params.cloth_resolution;
  result.csf_rigidness = csf.params.rigidness;
  result.csf_iterations = csf.params.interations;
  result.ground_indices.reserve(ground_indices.size());
  result.off_ground_indices.reserve(off_ground_indices.size());
  result.ground->reserve(ground_indices.size());
  result.obstacles->reserve(off_ground_indices.size());
  const auto appendIndexed = [&result](const std::vector<int>& indices, std::vector<std::int32_t>& saved,
                                       const CloudPtr& destination, const char* name) {
    for (const int index : indices) {
      if (index < 0 || static_cast<std::size_t>(index) >= result.finite_input->size()) {
        throw std::runtime_error(std::string("CSF 返回越界") + name + "索引");
      }
      saved.push_back(static_cast<std::int32_t>(index));
      destination->push_back(result.finite_input->points[static_cast<std::size_t>(index)]);
    }
  };
  appendIndexed(ground_indices, result.ground_indices, result.ground, "地面");
  appendIndexed(off_ground_indices, result.off_ground_indices, result.obstacles, "非地面");
  for (std::size_t index = 0; index < cloth.size(); index += 3U) {
    const double x = cloth[index];
    const double y = cloth[index + 1U];
    const double z = cloth[index + 2U];
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) continue;
    result.model->push_back(PointT(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)));
  }
  result.model->is_dense = true;
  result.ground->is_dense = true;
  result.obstacles->is_dense = true;
  return result;
}

}  // namespace

NativeOutput buildNativeOutput(const CloudPtr& raw, const std::string& backend) {
  if (backend == "grid_map") return buildGridMap(raw);
  if (backend == "csf") return buildCsf(raw);
  throw std::invalid_argument("原生输出后端必须为 grid_map 或 csf");
}

} // namespace pcdnav
