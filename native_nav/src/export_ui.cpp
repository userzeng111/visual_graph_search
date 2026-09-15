#include "pcdnav/core.hpp"

#include <filesystem>
#include <fstream>

namespace fs = std::filesystem;

namespace pcdnav {

static void writeXyzSample(const CloudPtr& cloud, const fs::path& path,
                           size_t max_pts = 150000) {
  if (!cloud || cloud->empty()) return;
  std::ofstream f(path);
  size_t step = std::max<size_t>(1, cloud->size() / max_pts);
  for (size_t i = 0; i < cloud->size(); i += step) {
    const auto& p = cloud->points[i];
    f << p.x << ' ' << p.y << ' ' << p.z << '\n';
  }
}

bool exportForUi(const Costmap& cm, const std::vector<PathPoint>& path,
                 const Plane& plane, const CloudPtr& filtered_pts,
                 const std::string& export_dir, double sx, double sy, double gx,
                 double gy, const DebugStages* stages) {
  if (export_dir.empty()) return false;
  fs::create_directories(export_dir);

  {
    std::ofstream f(fs::path(export_dir) / "region.raw", std::ios::binary);
    if (!f) return false;
    f.write(reinterpret_cast<const char*>(cm.region.data()),
            static_cast<std::streamsize>(cm.region.size()));
  }
  {
    std::ofstream f(fs::path(export_dir) / "lethal.raw", std::ios::binary);
    f.write(reinterpret_cast<const char*>(cm.lethal.data()),
            static_cast<std::streamsize>(cm.lethal.size()));
  }
  writeXyzSample(filtered_pts, fs::path(export_dir) / "cloud_top.xyz");

  // 调试阶段点云（导航页与调试页分离；调试页切换查看）
  if (stages) {
    writeXyzSample(stages->raw, fs::path(export_dir) / "stage_raw.xyz");
    writeXyzSample(stages->voxel, fs::path(export_dir) / "stage_voxel.xyz");
    writeXyzSample(stages->ground_cands, fs::path(export_dir) / "stage_ground.xyz");
    writeXyzSample(stages->zeroed, fs::path(export_dir) / "stage_zeroed.xyz");
    writeXyzSample(stages->height_band, fs::path(export_dir) / "stage_band.xyz");
  }

  {
    std::ofstream f(fs::path(export_dir) / "path.json");
    f << "{\"points\":[";
    for (size_t i = 0; i < path.size(); ++i) {
      if (i) f << ',';
      f << "{\"x\":" << path[i].x << ",\"y\":" << path[i].y
        << ",\"yaw\":" << path[i].yaw << '}';
    }
    f << "]}";
  }
  {
    double len = 0.0;
    for (size_t i = 1; i < path.size(); ++i)
      len += std::hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y);
    std::ofstream f(fs::path(export_dir) / "meta.json");
    f << "{";
    f << "\"rows\":" << cm.rows << ",\"cols\":" << cm.cols << ",";
    f << "\"resolution\":" << cm.resolution << ",";
    f << "\"origin_x\":" << cm.origin_x << ",\"origin_y\":" << cm.origin_y << ",";
    f << "\"plane\":{\"a\":" << plane.a << ",\"b\":" << plane.b
      << ",\"c\":" << plane.c << ",\"inlier\":" << plane.inlier_ratio << "},";
    f << "\"start\":{\"x\":" << sx << ",\"y\":" << sy << "},";
    f << "\"goal\":{\"x\":" << gx << ",\"y\":" << gy << "},";
    f << "\"path_length\":" << len << ",";
    f << "\"path_count\":" << path.size() << ",";
    f << "\"has_debug_stages\":" << (stages ? "true" : "false");
    f << "}";
  }
  return true;
}

}  // namespace pcdnav
