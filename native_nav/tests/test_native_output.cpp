#include "pcdnav/native_output.hpp"

#include <CSF.h>
#include <grid_map_pcl/GridMapPclLoader.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <limits>
#include <stdexcept>
#include <string>

namespace {

using namespace pcdnav;

void require(bool condition, const std::string& message) {
  if (!condition) throw std::runtime_error(message);
}

CloudPtr makeCloud() { return CloudPtr(new CloudT()); }

void add(const CloudPtr& cloud, float x, float y, float z) {
  cloud->push_back(PointT{x, y, z});
}

CloudPtr testCloud() {
  auto cloud = makeCloud();
  // 每个 0.1m grid_map 格至少四点；CSF 同时获得一个完整小平面和一处突起。
  for (int x = 0; x < 4; ++x) {
    for (int y = 0; y < 4; ++y) {
      const float px = 0.01F + static_cast<float>(x) * 0.1F;
      const float py = 0.01F + static_cast<float>(y) * 0.1F;
      add(cloud, px, py, 0.0F);
      add(cloud, px + 0.01F, py, 0.0F);
      add(cloud, px, py + 0.01F, 0.0F);
      add(cloud, px + 0.01F, py + 0.01F, 0.0F);
    }
  }
  add(cloud, 0.16F, 0.16F, 1.0F);
  PointT nonfinite;
  nonfinite.x = std::numeric_limits<float>::quiet_NaN();
  nonfinite.y = 0.0F;
  nonfinite.z = 0.0F;
  cloud->push_back(nonfinite);
  cloud->is_dense = false;
  return cloud;
}

CloudPtr gridTestCloud() {
  auto cloud = makeCloud();
  // grid_map 几何由输入范围确定。四个密集点明确位于同一 0.1m 格内，
  // 远端单点只用于形成缺测格，验证 NaN 不会被改写。
  add(cloud, 0.04F, 0.04F, 0.0F);
  add(cloud, 0.05F, 0.04F, 0.0F);
  add(cloud, 0.04F, 0.05F, 0.0F);
  add(cloud, 0.05F, 0.05F, 0.0F);
  add(cloud, 0.19F, 0.19F, 1.0F);
  PointT nonfinite;
  nonfinite.x = std::numeric_limits<float>::quiet_NaN();
  nonfinite.y = 0.0F;
  nonfinite.z = 0.0F;
  cloud->push_back(nonfinite);
  cloud->is_dense = false;
  return cloud;
}

CloudPtr finiteInput(const CloudPtr& cloud) {
  auto finite = makeCloud();
  for (const PointT& point : cloud->points) {
    if (std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z)) finite->push_back(point);
  }
  finite->is_dense = true;
  return finite;
}

grid_map::grid_map_pcl::NativeParameters gridDefaults() {
  grid_map::grid_map_pcl::NativeParameters parameters;
  parameters.num_threads = 4;
  parameters.translation = Eigen::Vector3d::Zero();
  parameters.rpy_intrinsic = Eigen::Vector3d::Zero();
  parameters.remove_outliers = false;
  parameters.outlier_mean_k = 10;
  parameters.outlier_stddev = 1.0;
  parameters.downsample = false;
  parameters.voxel_size = Eigen::Vector3d(0.02, 0.02, 0.02);
  parameters.cluster_tolerance = 0.05;
  parameters.cluster_min_points = 4;
  parameters.cluster_max_points = 1000000;
  parameters.use_max_height = false;
  parameters.resolution = 0.1;
  parameters.min_points_per_cell = 4;
  parameters.max_points_per_cell = 100000;
  return parameters;
}

std::uint32_t bits(float value) {
  std::uint32_t output = 0;
  std::memcpy(&output, &value, sizeof(output));
  return output;
}

void testGridMap() {
  const CloudPtr raw = gridTestCloud();
  const NativeOutput output = buildNativeOutput(raw, "grid_map");
  require(output.backend_id == "grid_map", "grid_map 后端标识错误");
  require(output.raw->size() == 6, "原始点云数量未保留");
  require(output.finite_input->size() == 5 && output.finite_source_indices.size() == 5 &&
          output.finite_source_indices.back() == 4,
          "有限输入或原始行映射错误");
  require(output.grid.available && output.grid.size_x > 0 && output.grid.size_y > 0,
          "grid_map 未返回原生几何");
  require(output.grid.elevation.size() == static_cast<std::size_t>(output.grid.size_x) *
          static_cast<std::size_t>(output.grid.size_y), "grid_map elevation 原矩阵尺寸错误");
  require(!output.model->empty(), "grid_map 原生高程模型为空");
  require(output.ground->empty() && output.obstacles->empty(),
          "grid_map 被伪造为原生逐点分类");
  // 直接上游调用是 oracle：不比较转换后 PCD，而是逐值比较原始 elevation 的全部位模式与几何。
  grid_map::GridMapPclLoader loader;
  loader.setParameters(gridDefaults());
  const CloudPtr finite = finiteInput(raw);
  loader.setInputCloud(finite);
  loader.preProcessInputCloud();
  loader.initializeGridMapGeometryFromInputCloud();
  loader.addLayerFromInputCloud("elevation");
  const grid_map::GridMap& oracle = loader.getGridMap();
  require(oracle.getSize().x() == output.grid.size_x && oracle.getSize().y() == output.grid.size_y &&
          oracle.getResolution() == output.grid.resolution && oracle.getLength().x() == output.grid.length_x &&
          oracle.getLength().y() == output.grid.length_y && oracle.getPosition().x() == output.grid.position_x &&
          oracle.getPosition().y() == output.grid.position_y, "grid_map 原生几何与上游 oracle 不一致");
  const auto& elevation = oracle.get("elevation");
  for (Eigen::Index index = 0; index < elevation.size(); ++index) {
    require(bits(elevation.data()[index]) == bits(output.grid.elevation[static_cast<std::size_t>(index)]),
            "grid_map 原生 elevation 位值与上游 oracle 不一致");
  }
  require(std::any_of(output.grid.elevation.begin(), output.grid.elevation.end(),
                      [](float value) { return std::isnan(value); }),
          "grid_map 对照数据未覆盖 NaN 原始格值");
  const auto directory = std::filesystem::temp_directory_path() / "pcdnav_test_native_grid_output";
  std::error_code error;
  std::filesystem::remove_all(directory, error);
  exportNativeOutput(output, directory.string());
  require(std::filesystem::file_size(directory / "native_grid_elevation.bin") ==
          output.grid.elevation.size() * sizeof(float), "grid_map 原生 elevation 文件字节数错误");
  std::ifstream meta(directory / "native_meta.json", std::ios::binary);
  const std::string text((std::istreambuf_iterator<char>(meta)), std::istreambuf_iterator<char>());
  require(text.find("\"layout\": \"Eigen column-major\"") != std::string::npos &&
          text.find("\"native_point_classification\": false") != std::string::npos,
          "grid_map 原生元数据契约缺失");
  std::filesystem::remove_all(directory, error);
}

void testCsfAndExport() {
  const CloudPtr raw = testCloud();
  const NativeOutput output = buildNativeOutput(raw, "csf");
  require(output.backend_id == "csf" && !output.model->empty(), "CSF 未返回原生布料模型");
  require(output.ground_indices.size() + output.off_ground_indices.size() == output.finite_input->size(),
          "CSF 原生索引未覆盖所有有效输入点");
  require(output.ground->size() == output.ground_indices.size() &&
          output.obstacles->size() == output.off_ground_indices.size(), "CSF 索引与点云不一致");
  // 直接 CSF 默认构造并调用一次，与新模块的原生索引和布料坐标逐项对照。
  const CloudPtr finite = finiteInput(raw);
  std::vector<csf::Point> points;
  points.reserve(finite->size());
  for (const PointT& point : finite->points) points.emplace_back(point.x, point.y, point.z);
  CSF oracle;
  oracle.setPointCloud(points);
  std::vector<int> oracle_ground, oracle_obstacles;
  std::vector<double> oracle_cloth;
  oracle.do_filtering_with_cloth(oracle_ground, oracle_obstacles, oracle_cloth);
  require(oracle_ground.size() == output.ground_indices.size() &&
          oracle_obstacles.size() == output.off_ground_indices.size() &&
          oracle_cloth.size() == output.cloth_coordinates.size(), "CSF 原生结果尺寸与上游 oracle 不一致");
  for (std::size_t index = 0; index < oracle_ground.size(); ++index) {
    require(oracle_ground[index] == output.ground_indices[index], "CSF 地面原生索引与上游 oracle 不一致");
  }
  for (std::size_t index = 0; index < oracle_obstacles.size(); ++index) {
    require(oracle_obstacles[index] == output.off_ground_indices[index], "CSF 非地面原生索引与上游 oracle 不一致");
  }
  for (std::size_t index = 0; index < oracle_cloth.size(); ++index) {
    require(oracle_cloth[index] == output.cloth_coordinates[index] ||
            (std::isnan(oracle_cloth[index]) && std::isnan(output.cloth_coordinates[index])),
            "CSF 布料原始 double 坐标与上游 oracle 不一致");
  }
  const auto directory = std::filesystem::temp_directory_path() / "pcdnav_test_native_output";
  std::error_code error;
  std::filesystem::remove_all(directory, error);
  exportNativeOutput(output, directory.string());
  require(std::filesystem::exists(directory / "native_meta.json"), "未导出原生元数据");
  require(std::filesystem::file_size(directory / "native_ground_indices.bin") ==
          output.ground_indices.size() * sizeof(std::int32_t), "CSF 地面索引字节数错误");
  require(std::filesystem::file_size(directory / "native_csf_cloth.bin") ==
          output.cloth_coordinates.size() * sizeof(double), "CSF 原始布料 double 文件字节数错误");
  std::ifstream meta(directory / "native_meta.json", std::ios::binary);
  const std::string text((std::istreambuf_iterator<char>(meta)), std::istreambuf_iterator<char>());
  require(text.find("\"mode\": \"native_output\"") != std::string::npos &&
          text.find("\"index_space\": \"finite_input\"") != std::string::npos,
          "原生元数据契约缺失");
  std::filesystem::remove_all(directory, error);
}

}  // namespace

int main() {
  try {
    testGridMap();
    testCsfAndExport();
    return 0;
  } catch (const std::exception& error) {
    return (std::cerr << "原生输出测试失败：" << error.what() << "\n", 1);
  }
}
