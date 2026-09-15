#pragma once
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace pcdnav {

using PointT = pcl::PointXYZ;
using CloudT = pcl::PointCloud<PointT>;
using CloudPtr = CloudT::Ptr;

struct Plane {
  double a = 0.0, b = 0.0, c = 0.0;  // z = a x + b y + c
  double inlier_ratio = 0.0;
};

struct Costmap {
  int rows = 0, cols = 0;
  double origin_x = 0.0, origin_y = 0.0;
  double resolution = 0.2;
  // 0 free, 1 lethal, 2 low, 3 high-only, 4 inflation
  std::vector<uint8_t> region;
  std::vector<uint8_t> lethal;  // 0/1

  bool inBounds(int r, int c) const {
    return r >= 0 && r < rows && c >= 0 && c < cols;
  }
  int index(int r, int c) const { return r * cols + c; }
  bool isLethal(int r, int c) const {
    return !inBounds(r, c) || lethal[index(r, c)] != 0;
  }
  void worldToCell(double x, double y, int& r, int& c) const {
    c = static_cast<int>(std::floor((x - origin_x) / resolution));
    r = static_cast<int>(std::floor((y - origin_y) / resolution));
  }
  void cellToWorld(int r, int c, double& x, double& y) const {
    x = origin_x + (c + 0.5) * resolution;
    y = origin_y + (r + 0.5) * resolution;
  }
};

struct Vehicle {
  double length = 2.0;
  double width = 1.0;
  double height = 1.5;
  double headroom = 0.5;
  double safety_margin = 0.2;
  double inflationRadius() const {
    return 0.5 * std::max(length, width) + safety_margin;
  }
  double lethalHeight() const { return height + headroom; }
};

struct GroundOptions {
  double voxel_xy = 2.0;
  double low_percentile = 15.0;
  double inlier_threshold = 0.15;
  double min_normal_z = 0.92;
};

struct PipelineOptions {
  double voxel_size = 0.15;
  double resolution = 0.20;
  double z_min = 0.25;
  double z_max = 2.00;
  int min_points_per_cell = 1;
  bool use_ground_plane = true;
  bool debug = false;
  GroundOptions ground;
  Vehicle vehicle;
};

// 点云 IO / 预处理
CloudPtr loadPcd(const std::string& path);
CloudPtr voxelDownsample(const CloudPtr& in, double leaf);
Plane estimateLocalGroundPlane(const CloudPtr& in, const GroundOptions& opt,
                               CloudPtr* candidates_out = nullptr);
CloudPtr normalizeGroundToZero(const CloudPtr& in, const Plane& plane,
                               bool local_min = true, double cell = 1.0);
CloudPtr heightBandFilter(const CloudPtr& in, double z_min, double z_max);

// 代价地图
Costmap buildRegionalCostmap(const CloudPtr& ground_zero_pts,
                             const Vehicle& veh, double resolution,
                             int min_points);

// 规划：膨胀图上 8 连通 A*
struct PathPoint {
  double x, y, yaw;
};
std::vector<PathPoint> planGridAStar(const Costmap& cm, double sx, double sy,
                                     double gx, double gy);

// 调试可视化（VTK 弹窗，仅 CLI --debug-vtk）
void showCloudVtk(const CloudPtr& cloud, const std::string& title,
                  const Plane* plane = nullptr, bool block = true);

// 导出给 Electron：代价图 PGM + 路径/元数据 JSON + 可选点云 XYZ
struct DebugStages {
  CloudPtr raw;
  CloudPtr voxel;
  CloudPtr ground_cands;
  CloudPtr zeroed;
  CloudPtr height_band;
};

bool exportForUi(const Costmap& cm, const std::vector<PathPoint>& path,
                 const Plane& plane, const CloudPtr& filtered_pts,
                 const std::string& export_dir, double sx, double sy, double gx,
                 double gy, const DebugStages* stages = nullptr);

}  // namespace pcdnav
