#include "pcdnav/io/native_export.hpp"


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

} // namespace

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
