#include "pcdnav/core.hpp"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string>

using namespace pcdnav;

static void usage() {
  std::cout
      << "pcdnav_cli --pcd <path> [--export-dir <dir>] [--debug-vtk]\n"
      << "  [--start x,y] [--goal x,y] [--resolution 0.2] [--voxel 0.15]\n"
      << "  [--vehicle 2,1,1.5,0.5]  # 长,宽,高,头碰\n"
      << "默认：体素地面平面 → 分层代价地图 → 栅格A*寻路，无弹窗。\n"
      << "--export-dir 导出 region.raw/path.json/meta.json 供 Electron 内嵌显示。\n"
      << "--debug-vtk 才弹 VTK 调试窗（不推荐日常使用）。\n";
}

int main(int argc, char** argv) {
  std::string pcd;
  std::string export_dir;
  bool debug_vtk = false;
  double sx = 0, sy = 0, gx = 0, gy = 0;
  bool has_s = false, has_g = false;
  PipelineOptions opt;

  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    auto next = [&](const char* name) -> const char* {
      if (i + 1 >= argc) {
        std::cerr << "缺少参数 " << name << "\n";
        std::exit(2);
      }
      return argv[++i];
    };
    if (a == "--pcd")
      pcd = next("--pcd");
    else if (a == "--export-dir")
      export_dir = next("--export-dir");
    else if (a == "--debug" || a == "--debug-vtk")
      debug_vtk = true;
    else if (a == "--resolution")
      opt.resolution = std::atof(next("--resolution"));
    else if (a == "--voxel")
      opt.voxel_size = std::atof(next("--voxel"));
    else if (a == "--start") {
      if (std::sscanf(next("--start"), "%lf,%lf", &sx, &sy) == 2) has_s = true;
    } else if (a == "--goal") {
      if (std::sscanf(next("--goal"), "%lf,%lf", &gx, &gy) == 2) has_g = true;
    } else if (a == "--vehicle") {
      double L, W, H, HR;
      if (std::sscanf(next("--vehicle"), "%lf,%lf,%lf,%lf", &L, &W, &H, &HR) == 4) {
        opt.vehicle.length = L;
        opt.vehicle.width = W;
        opt.vehicle.height = H;
        opt.vehicle.headroom = HR;
      }
    } else if (a == "-h" || a == "--help") {
      usage();
      return 0;
    }
  }
  if (pcd.empty()) {
    usage();
    return 2;
  }
  opt.debug = debug_vtk;

  auto t0 = std::chrono::steady_clock::now();
  try {
    DebugStages stages;
    auto cloud = loadPcd(pcd);
    stages.raw = cloud;
    std::cout << "[1] 读取点云 N=" << cloud->size() << "\n";
    if (debug_vtk) showCloudVtk(cloud, "原始点云");

    cloud = voxelDownsample(cloud, opt.voxel_size);
    stages.voxel = cloud;
    std::cout << "[2] 体素降采样 N=" << cloud->size() << "\n";
    if (debug_vtk) showCloudVtk(cloud, "体素降采样");

    CloudPtr cands;
    Plane plane;
    if (opt.use_ground_plane) {
      plane = estimateLocalGroundPlane(cloud, opt.ground, &cands);
      stages.ground_cands = cands;
      std::cout << "[3] 体素地面候选 → 局部平面 z=" << plane.a << "x+(" << plane.b
                << ")y+(" << plane.c << ") 内点=" << plane.inlier_ratio << "\n";
      if (debug_vtk) showCloudVtk(cands, "体素地面候选+平面", &plane);
      cloud = normalizeGroundToZero(cloud, plane, true, 1.0);
      stages.zeroed = cloud;
      std::cout << "[4] 地面归零（车高相对此平面叠加）\n";
      if (debug_vtk) showCloudVtk(cloud, "地面归零后");
    }

    cloud = heightBandFilter(cloud, -0.05, opt.vehicle.lethalHeight() + 1.0);
    stages.height_band = cloud;
    std::cout << "[5] 车高带过滤后 N=" << cloud->size() << "\n";

    auto cm = buildRegionalCostmap(cloud, opt.vehicle, opt.resolution,
                                   opt.min_points_per_cell);
    std::cout << "[6] 分层代价地图 " << cm.rows << "x" << cm.cols << " @ "
              << opt.resolution << " m（低障/车体致命/高空/膨胀）\n";

    // 起终点
    if (!has_s || !has_g) {
      int r0 = -1, c0 = -1, r1 = -1, c1 = -1;
      for (int r = 0; r < cm.rows && r0 < 0; ++r)
        for (int c = 0; c < cm.cols; ++c) {
          uint8_t v = cm.region[cm.index(r, c)];
          if (v == 0 || v == 3) {
            r0 = r;
            c0 = c;
            break;
          }
        }
      for (int r = cm.rows - 1; r >= 0 && r1 < 0; --r)
        for (int c = cm.cols - 1; c >= 0; --c) {
          uint8_t v = cm.region[cm.index(r, c)];
          if (v == 0 || v == 3) {
            r1 = r;
            c1 = c;
            break;
          }
        }
      if (r0 >= 0 && r1 >= 0) {
        cm.cellToWorld(r0, c0, sx, sy);
        cm.cellToWorld(r1, c1, gx, gy);
        has_s = has_g = true;
        std::cout << "[7] 自动起终点 (" << sx << "," << sy << ") -> (" << gx
                  << "," << gy << ")\n";
      }
    }
    if (!has_s || !has_g) {
      std::cerr << "[错误] 无法确定起终点\n";
      return 1;
    }

    // 代价地图上寻路
    auto path = planGridAStar(cm, sx, sy, gx, gy);
    double len = 0.0;
    for (size_t i = 1; i < path.size(); ++i)
      len += std::hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y);
    std::cout << "[8] 代价地图 A* 寻路：点数=" << path.size()
              << " 长度≈" << len << " m\n";

    if (!export_dir.empty()) {
      if (exportForUi(cm, path, plane, cloud, export_dir, sx, sy, gx, gy, &stages))
        std::cout << "[9] 已导出导航+调试数据: " << export_dir << "\n";
      else
        std::cerr << "[警告] 导出失败\n";
    }

    auto t1 = std::chrono::steady_clock::now();
    std::cout << "总耗时 "
              << std::chrono::duration_cast<std::chrono::milliseconds>(t1 - t0)
                     .count()
              << " ms\n";
  } catch (const std::exception& ex) {
    std::cerr << "[错误] " << ex.what() << "\n";
    return 1;
  }
  return 0;
}
