#pragma once

#include "pcdnav/core.hpp"

#include <cstdint>
#include <limits>
#include <string>
#include <vector>

namespace pcdnav {

// grid_map 原生 elevation 层的几何与字节序列。elevation 保留 Eigen 默认列主序：
// offset = x_index + size_x * y_index；NaN 的 IEEE 位模式不改写。
struct NativeGridGeometry {
  bool available = false;
  int size_x = 0;
  int size_y = 0;
  double resolution = std::numeric_limits<double>::quiet_NaN();
  double length_x = std::numeric_limits<double>::quiet_NaN();
  double length_y = std::numeric_limits<double>::quiet_NaN();
  double position_x = std::numeric_limits<double>::quiet_NaN();
  double position_y = std::numeric_limits<double>::quiet_NaN();
  std::vector<float> elevation;
};

// 与生产代价地图彻底分离的第三方算法原始构建结果。
// raw 是调用方传入的完整 PointXYZ 点云；finite_input 仅跳过非有限坐标，保持原有顺序，
// 不执行体素、离群点、支撑筛选、重分类或代价图构建。
struct NativeOutput {
  std::string backend_id;
  std::string backend_label;
  std::string backend_revision;
  CloudPtr raw{new CloudT};
  CloudPtr finite_input{new CloudT};
  CloudPtr model{new CloudT};
  CloudPtr ground{new CloudT};
  CloudPtr obstacles{new CloudT};
  // finite_input 的第 i 个点来自 raw 的哪一行。CSF 索引先指向 finite_input，再以此映回 raw。
  std::vector<std::uint64_t> finite_source_indices;
  // CSF 原始返回索引；grid_map 没有原生逐点地面分类，两个数组保持空。
  std::vector<std::int32_t> ground_indices;
  std::vector<std::int32_t> off_ground_indices;
  // CSF do_filtering_with_cloth 原样返回的 double 三元组，含全部节点及原始 NaN 位模式。
  std::vector<double> cloth_coordinates;
  NativeGridGeometry grid;
  // 仅记录第三方算法实际使用的固定默认参数，供导出复现，不接受本项目导航参数。
  double csf_time_step = std::numeric_limits<double>::quiet_NaN();
  bool csf_slope_smoothing = false;
  double csf_class_threshold = std::numeric_limits<double>::quiet_NaN();
  double csf_cloth_resolution = std::numeric_limits<double>::quiet_NaN();
  int csf_rigidness = 0;
  int csf_iterations = 0;
};

NativeOutput buildNativeOutput(const CloudPtr& raw, const std::string& backend);

// 写入 schema_version=1 的 native_meta.json、二进制 PCD 和原生矩阵/索引文件；失败抛出中文异常。
void exportNativeOutput(const NativeOutput& result, const std::string& directory);

}  // namespace pcdnav
