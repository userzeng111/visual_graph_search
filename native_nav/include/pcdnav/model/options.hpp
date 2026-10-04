#pragma once

#include <cmath>
#include <string>

namespace pcdnav {

struct Vehicle {
  double length=2,width=1,height=1.5,headroom=.5,safety_margin=.2;
  double wheelbase=1.5,min_turn_radius=4;
  double inflationRadius() const { return .5*std::hypot(length,width)+safety_margin; }
  double lethalHeight() const { return height+headroom; }
};
struct GroundOptions {
  double voxel_xy=6,low_percentile=30,inlier_threshold=.12,classification_threshold=.06,min_normal_z=.92;
  int iterations=150,min_inliers=6;
  double max_rms=.08,max_step=.20,support_radius=.35,min_inlier_ratio=.5,min_coverage_ratio=.2,cluster_tolerance=.4;
  bool enable_surface_growth=true;
};
struct PipelineOptions {
  // 障碍高度参照可跨越墙边遮挡，但始终受有限半径约束；不用于填充可通行地面。
  double voxel_size=0,resolution=.2,noise_radius=.35,obstacle_ground_radius=3.0;
  int min_points_per_cell=1,noise_min_neighbors=3;
  bool enable_noise_filter=true,enable_ground_normalization=true,enable_ground_ghost_removal=true;
  // 分离后只在非地面点中查询邻居；小簇审核不修改地面支撑。
  bool enable_post_noise_filter=true;
  bool enable_fragment_filter=true;
  double post_noise_radius=.35;
  int post_noise_min_neighbors=3,processing_threads=0; // 0自动（最多8），1串行。
  // 可收紧现行小分量审核门槛；同道路、无实体与车辆净空约束始终保留。
  int normalize_max_cells=4,normalize_max_points=12,normalize_min_neighbors=5;
  double normalize_max_depth=.12;
  int ghost_max_cells=4,ghost_max_points=12,ghost_min_neighbors=4,ghost_mean_neighbors=5;
  double ghost_max_depth=.18;
  int completion_max_cells=9;
  double completion_max_span=1;
  bool enable_inflation=false,enable_terrain_limits=false,enable_ground_completion=true;
  std::string ground_backend="local"; // local、grid_map、csf。
  double grid_cluster_tolerance=.15;
  int grid_min_cluster_points=2;
  double csf_resolution=.5,csf_threshold=.12;
  int csf_rigidness=2,csf_iterations=500;
  bool csf_slope_smoothing=true;
  GroundOptions ground;
  Vehicle vehicle;
};

} // namespace pcdnav
