/*
 * 原生参数注入适配层。
 *
 * 此文件不替换 grid_map_pcl 的栅格内聚类算法；它仅以 C++ 结构替代
 * 上游 ROS/YAML 参数入口，使离线程序不需要 ROS 运行时。
 */
#pragma once

#include <Eigen/Core>

namespace grid_map {
namespace grid_map_pcl {

struct NativeParameters {
  unsigned int num_threads = 1;
  Eigen::Vector3d translation{0.0, 0.0, 0.0};
  Eigen::Vector3d rpy_intrinsic{0.0, 0.0, 0.0};
  bool remove_outliers = false;
  int outlier_mean_k = 10;
  double outlier_stddev = 1.0;
  bool downsample = false;
  Eigen::Vector3d voxel_size{0.05, 0.05, 0.05};
  double cluster_tolerance = 0.3;
  unsigned int cluster_min_points = 2;
  unsigned int cluster_max_points = 1000000;
  bool use_max_height = false;
  double resolution = 0.1;
  unsigned int min_points_per_cell = 2;
  unsigned int max_points_per_cell = 100000;
};

}  // namespace grid_map_pcl
}  // namespace grid_map
