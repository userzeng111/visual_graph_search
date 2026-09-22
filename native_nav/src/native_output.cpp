#include "pcdnav/native_output.hpp"

#include <CSF.h>
#include <grid_map_pcl/GridMapPclLoader.hpp>

#include <pcl/io/pcd_io.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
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

template <typename T>
void writeLittleEndian(const std::filesystem::path& file, const std::vector<T>& values) {
  static_assert(std::is_trivially_copyable<T>::value, "只允许写入平凡字节类型");
  const std::uint16_t endian_probe = 1;
  const bool little_endian = *reinterpret_cast<const std::uint8_t*>(&endian_probe) == 1;
  std::ofstream out(file, std::ios::binary | std::ios::trunc);
  if (!out) throw std::runtime_error("无法写入原生输出文件：" + file.string());
  for (const T& value : values) {
    std::uint8_t bytes[sizeof(T)];
    std::memcpy(bytes, &value, sizeof(T));
    if (little_endian) {
      out.write(reinterpret_cast<const char*>(bytes), static_cast<std::streamsize>(sizeof(T)));
    } else {
      std::reverse(bytes, bytes + sizeof(T));
      out.write(reinterpret_cast<const char*>(bytes), static_cast<std::streamsize>(sizeof(T)));
    }
  }
  if (!out) throw std::runtime_error("写入原生输出文件失败：" + file.string());
}

void writePcd(const std::filesystem::path& file, const CloudPtr& cloud) {
  if (!cloud) throw std::runtime_error("原生输出点云为空指针");
  if (cloud->empty()) {
    std::ofstream out(file, std::ios::binary | std::ios::trunc);
    if (!out) throw std::runtime_error("无法写入空原生 PCD：" + file.string());
    out << "# .PCD v0.7 - Point Cloud Data file format\n"
        << "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
        << "WIDTH 0\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS 0\nDATA binary\n";
    if (!out) throw std::runtime_error("写入空原生 PCD失败：" + file.string());
    return;
  }
  if (pcl::io::savePCDFileBinary(file.u8string(), *cloud) != 0) {
    throw std::runtime_error("无法写入原生 PCD：" + file.u8string());
  }
}

std::string jsonEscape(const std::string& value) {
  std::string escaped;
  escaped.reserve(value.size() + 8U);
  for (const char ch : value) {
    switch (ch) {
      case '\\': escaped += "\\\\"; break;
      case '"': escaped += "\\\""; break;
      case '\n': escaped += "\\n"; break;
      case '\r': escaped += "\\r"; break;
      case '\t': escaped += "\\t"; break;
      default:
        if (static_cast<unsigned char>(ch) < 0x20U) escaped += " ";
        else escaped += ch;
    }
  }
  return escaped;
}

const char* jsonBool(bool value) { return value ? "true" : "false"; }

void writeMeta(const NativeOutput& result, const std::filesystem::path& directory) {
  const std::filesystem::path file = directory / "native_meta.json";
  std::ofstream out(file, std::ios::binary | std::ios::trunc);
  if (!out) throw std::runtime_error("无法写入原生输出元数据：" + file.string());
  out << std::setprecision(17);
  const std::size_t skipped = result.raw->size() - result.finite_input->size();
  out << "{\n"
      << "  \"schema_version\": 1,\n"
      << "  \"mode\": \"native_output\",\n"
      << "  \"backend_id\": \"" << jsonEscape(result.backend_id) << "\",\n"
      << "  \"backend_label\": \"" << jsonEscape(result.backend_label) << "\",\n"
      << "  \"backend_revision\": \"" << jsonEscape(result.backend_revision) << "\",\n"
      << "  \"stages\": [";
  if (result.backend_id == "grid_map") {
    out << "\"raw\", \"terrain\"";
  } else {
    out << "\"raw\", \"terrain\", \"segmentation\", \"ground\", \"obstacles\"";
  }
  out << "],\n"
      << "  \"counts\": {\"raw\": " << result.raw->size()
      << ", \"finite_input\": " << result.finite_input->size()
      << ", \"skipped_nonfinite\": " << skipped
      << ", \"model\": " << result.model->size()
      << ", \"ground\": " << result.ground->size()
      << ", \"obstacles\": " << result.obstacles->size() << "},\n"
      << "  \"files\": {\n"
      << "    \"raw\": \"native_raw.pcd\",\n"
      << "    \"finite_input\": \"native_finite_input.pcd\",\n"
      << "    \"finite_source_indices\": {\"file\": \"native_finite_source_indices.bin\", \"scalar\": \"uint64\", \"byte_order\": \"little-endian\", \"index_space\": \"finite_input_to_raw\"},\n"
      << "    \"model_preview\": \"native_model.pcd\"";
  if (result.backend_id == "csf") {
    out << ",\n    \"ground\": \"native_ground.pcd\",\n"
        << "    \"obstacles\": \"native_obstacles.pcd\"";
  }
  out << "\n"
      << "  },\n";
  if (result.backend_id == "grid_map") {
    const NativeGridGeometry& grid = result.grid;
    out << "  \"parameters\": {\"source\": \"ANYbotics/grid_map cdd0ea2 grid_map_pcl/config/parameters.yaml\", \"configured_num_threads\": 4, \"parallelism\": \"serial build\", \"runtime_threads\": 1, \"remove_outliers\": false, \"outlier_mean_k\": 10, \"outlier_stddev\": 1, \"downsample\": false, \"voxel_size\": [0.02, 0.02, 0.02], \"translation\": [0, 0, 0], \"rpy_intrinsic\": [0, 0, 0], \"cluster_tolerance\": 0.05, \"cluster_min_points\": 4, \"cluster_max_points\": 1000000, \"use_max_height\": false, \"resolution\": 0.1, \"min_points_per_cell\": 4, \"max_points_per_cell\": 100000},\n"
        << "  \"grid_map\": {\n"
        << "    \"geometry\": {\"size_x\": " << grid.size_x << ", \"size_y\": " << grid.size_y
        << ", \"resolution\": " << grid.resolution << ", \"length_x\": " << grid.length_x
        << ", \"length_y\": " << grid.length_y << ", \"position_x\": " << grid.position_x
        << ", \"position_y\": " << grid.position_y << "},\n"
        << "    \"elevation\": {\"file\": \"native_grid_elevation.bin\", \"scalar\": \"float32\", \"byte_order\": \"little-endian\", \"layout\": \"Eigen column-major\", \"offset\": \"x_index + size_x * y_index\", \"nan\": \"preserved\", \"count\": " << grid.elevation.size() << "},\n"
        << "    \"native_point_classification\": false\n"
        << "  }\n";
  } else {
    out << "  \"parameters\": {\"source\": \"CSF C++ 构造函数默认值\", \"time_step\": " << result.csf_time_step
        << ", \"slope_smoothing\": " << jsonBool(result.csf_slope_smoothing)
        << ", \"class_threshold\": " << result.csf_class_threshold
        << ", \"cloth_resolution\": " << result.csf_cloth_resolution
        << ", \"rigidness\": " << result.csf_rigidness
        << ", \"iterations\": " << result.csf_iterations << "},\n"
        << "  \"csf\": {\n"
        << "    \"cloth_coordinates\": {\"file\": \"native_csf_cloth.bin\", \"scalar\": \"float64\", \"byte_order\": \"little-endian\", \"layout\": \"xyz triples\", \"nan\": \"preserved\", \"count\": " << result.cloth_coordinates.size() / 3U << "},\n"
        << "    \"model_preview\": \"native_model.pcd\",\n"
        << "    \"ground_indices\": {\"file\": \"native_ground_indices.bin\", \"scalar\": \"int32\", \"byte_order\": \"little-endian\", \"index_space\": \"finite_input\", \"count\": " << result.ground_indices.size() << "},\n"
        << "    \"off_ground_indices\": {\"file\": \"native_off_ground_indices.bin\", \"scalar\": \"int32\", \"byte_order\": \"little-endian\", \"index_space\": \"finite_input\", \"count\": " << result.off_ground_indices.size() << "}\n"
        << "  }\n";
  }
  out << "}\n";
  if (!out) throw std::runtime_error("写入原生输出元数据失败：" + file.string());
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

void exportNativeOutput(const NativeOutput& result, const std::string& directory) {
  if (result.backend_id != "grid_map" && result.backend_id != "csf") {
    throw std::invalid_argument("无法导出未知原生后端");
  }
  if (directory.empty()) throw std::invalid_argument("原生输出目录为空");
  const std::filesystem::path root = std::filesystem::u8path(directory);
  std::error_code error;
  std::filesystem::create_directories(root, error);
  if (error) throw std::runtime_error("无法创建原生输出目录：" + root.string());
  writePcd(root / "native_raw.pcd", result.raw);
  writePcd(root / "native_finite_input.pcd", result.finite_input);
  writePcd(root / "native_model.pcd", result.model);
  writeLittleEndian(root / "native_finite_source_indices.bin", result.finite_source_indices);
  if (result.backend_id == "grid_map") {
    if (!result.grid.available || result.grid.elevation.size() !=
        static_cast<std::size_t>(result.grid.size_x) * static_cast<std::size_t>(result.grid.size_y)) {
      throw std::runtime_error("grid_map 原生高程数据不完整");
    }
    writeLittleEndian(root / "native_grid_elevation.bin", result.grid.elevation);
  } else {
    writePcd(root / "native_ground.pcd", result.ground);
    writePcd(root / "native_obstacles.pcd", result.obstacles);
    if (result.cloth_coordinates.size() % 3U != 0U) {
      throw std::runtime_error("CSF 原生布料坐标数据不完整");
    }
    writeLittleEndian(root / "native_csf_cloth.bin", result.cloth_coordinates);
    writeLittleEndian(root / "native_ground_indices.bin", result.ground_indices);
    writeLittleEndian(root / "native_off_ground_indices.bin", result.off_ground_indices);
  }
  writeMeta(result, root);
}

}  // namespace pcdnav
