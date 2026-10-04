#pragma once

#include "pcdnav/model/point_cloud.hpp"
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace pcdnav {

struct Plane {
  double a=0,b=0,c=0; // 地图坐标中的 z=ax+by+c
  double inlier_ratio=0,rms=0;
  bool valid=false;
  double height(double x,double y) const { return a*x+b*y+c; }
};
struct LocalSurface {
  Plane plane;
  int support=0;
};
struct LocalPlane {
  double x=0,y=0,size=0;
  Plane plane;
  int points=0,inliers=0;
  // 仅在初次拟合失败后，由更低分位候选并连接到原有锚点时置位。
  bool recovered=false;
  // 只在本6m粗块内生长的同层局部面；无效细格不产生新的地面支撑，也不跨块合面。
  // height() 的粗面回退服务于受支撑局部面或严格粗RANSAC种子的外推参考，
  // 调用方不得据此放行无效细格。
  double surface_resolution=0;
  int surface_cols=0,surface_rows=0;
  std::vector<LocalSurface> local_surfaces;
  int surfaceIndexAt(double px,double py) const {
    if (surface_resolution<=0 || surface_cols<=0 || surface_rows<=0 ||
        local_surfaces.size()!=static_cast<std::size_t>(surface_cols)*surface_rows ||
        px<x-1e-9 || py<y-1e-9 || px>x+size+1e-9 || py>y+size+1e-9) {
      return -1;
    }
    int col=static_cast<int>(std::floor((px-x)/surface_resolution));
    int row=static_cast<int>(std::floor((py-y)/surface_resolution));
    // VTK边框会精确取右/上边界，归入最后一格。
    if (col==surface_cols && std::fabs(px-(x+size))<=1e-9) col=surface_cols-1;
    if (row==surface_rows && std::fabs(py-(y+size))<=1e-9) row=surface_rows-1;
    if (col<0 || row<0 || col>=surface_cols || row>=surface_rows) return -1;
    const int index=row*surface_cols+col;
    return local_surfaces[static_cast<std::size_t>(index)].plane.valid?index:-1;
  }
  double height(double px,double py,int fallback_surface=-1) const {
    const int local=surfaceIndexAt(px,py);
    if (local>=0) return local_surfaces[static_cast<std::size_t>(local)].plane.height(px,py);
    if (fallback_surface>=0 &&
        static_cast<std::size_t>(fallback_surface)<local_surfaces.size() &&
        local_surfaces[static_cast<std::size_t>(fallback_surface)].plane.valid) {
      return local_surfaces[static_cast<std::size_t>(fallback_surface)].plane.height(px,py);
    }
    return plane.height(px,py);
  }
  // 按已选中的受支撑细格外推，供道路连续性和墙边障碍参考使用；不让查询点
  // 恰好落入另一细格而替换该参考面。
  double heightFromSurface(double px,double py,int surface) const {
    if (surface>=0 && static_cast<std::size_t>(surface)<local_surfaces.size() &&
        local_surfaces[static_cast<std::size_t>(surface)].plane.valid) {
      return local_surfaces[static_cast<std::size_t>(surface)].plane.height(px,py);
    }
    return plane.height(px,py);
  }
};
// 外部算法原生高程采样；有限模型值不代表该格已有地面观测。
// 索引为 row * cols + col，列沿地图+X，行沿地图+Y。
struct TerrainRaster {
  int rows=0,cols=0;
  double origin_x=0,origin_y=0,resolution=.2;
  std::vector<double> height;
  // 原始点支撑的格记1；仅模拟/插值得到的格仍为0。
  std::vector<uint8_t> observed;
};
struct GroundResult {
  std::vector<LocalPlane> patches;
  CloudPtr candidates{new CloudT},ground{new CloudT},obstacles{new CloudT};
  CloudPtr relative{new CloudT}; // 非地面点，Z 为相对局部地面的高度
  CloudPtr obstacles_before_noise{new CloudT},post_noise_rejected{new CloudT};
  CloudPtr fragment_rejected{new CloudT}; // 有实际地面包围证据的负残差小簇，属于后滤剔除点的子集。
  std::size_t fragment_candidate_attempts=0; // 超限连通分量可能有多个保守尝试，不是独立簇数。
  std::int64_t separation_ms=0,post_noise_ms=0;
  std::shared_ptr<TerrainRaster> terrain;
  CloudPtr model_points{new CloudT}; // 外部算法的高程/模拟面，地图绝对XYZ。
  std::string backend_id="local",backend_label="自实现局部平面",backend_revision;
};

} // namespace pcdnav
