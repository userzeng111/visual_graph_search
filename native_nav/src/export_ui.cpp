#include "pcdnav/core.hpp"
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <stdexcept>

namespace pcdnav {
namespace fs = std::filesystem;
static std::ofstream output(const fs::path& p) {
  std::ofstream f(p, std::ios::binary);
  f.exceptions(std::ios::badbit | std::ios::failbit);
  f << std::setprecision(10);
  return f;
}
static std::string quoted(const std::string& s) {
  std::string out="\"";
  for (unsigned char c:s) {
    if(c=='"'||c=='\\') { out+='\\'; out+=c; }
    else if(c=='\n') out+="\\n";
    else if(c=='\r') out+="\\r";
    else if(c=='\t') out+="\\t";
    else if(c>=32) out+=c;
  }
  return out+'"';
}
static void number(std::ostream& f,double value) {
  if(std::isfinite(value)) f<<value; else f<<"null";
}
static void points(std::ostream& f,const std::vector<PathPoint>& path) {
  f<<'[';
  for(size_t i=0;i<path.size();++i) {
    if(i) f<<',';
    const auto& p=path[i];
    f<<"{\"x\":"<<p.x<<",\"y\":"<<p.y<<",\"yaw\":"<<p.yaw<<",\"z\":";
    number(f,p.z);f<<'}';
  }
  f<<']';
}
static void xyz(const CloudPtr& cloud,const fs::path& p) {
  auto f=output(p);
  if(cloud) {
    const size_t step=std::max<size_t>(1,(cloud->size()+149999)/150000);
    for(size_t i=0;i<cloud->size();i+=step) {
      const auto& q=cloud->points[i];
      if(std::isfinite(q.x)&&std::isfinite(q.y)&&std::isfinite(q.z)) f<<q.x<<' '<<q.y<<' '<<q.z<<'\n';
    }
  }
  f.close();
}
static size_t cloudSize(const CloudPtr& cloud) { return cloud ? cloud->size() : 0; }
static size_t markedCells(const std::vector<uint8_t>& values) {
  return static_cast<size_t>(std::count_if(values.begin(), values.end(),
      [](uint8_t value) { return value != 0; }));
}
bool exportForUi(const Costmap& cm,const PlanResult& plan,const GroundResult& ground,
                 const DebugStages& stages,const PipelineOptions& options,
                 const std::string& directory,std::string& error) {
  try {
    const fs::path dir=fs::u8path(directory);fs::create_directories(dir);
    for(const auto& item:std::vector<std::pair<std::string,const std::vector<uint8_t>*>>{
        {"region.raw",&cm.region},{"base_region.raw",&cm.base_region},{"lethal.raw",&cm.lethal},{"inflated.raw",&cm.inflated},{"layer_mask.raw",&cm.layer_mask},{"unclassified.raw",&cm.unclassified},{"occupied.raw",&cm.occupied}}) {
      auto f=output(dir/item.first);
      f.write(reinterpret_cast<const char*>(item.second->data()),static_cast<std::streamsize>(item.second->size()));f.close();
    }
    auto f=output(dir/"path.json");
    f<<"{\"success\":"<<(plan.success?"true":"false")<<",\"fallback\":"<<(plan.fallback?"true":"false")
     <<",\"message\":"<<quoted(plan.message)<<",\"failed_segment\":"<<plan.failed_segment<<",\"points\":";
    points(f,plan.path);f<<",\"waypoints\":";points(f,plan.waypoints);f<<'}';f.close();
    double length=0;for(size_t i=1;i<plan.path.size();++i)length+=std::hypot(plan.path[i].x-plan.path[i-1].x,plan.path[i].y-plan.path[i-1].y);
    const size_t recovered_ground_patches=static_cast<size_t>(std::count_if(
        ground.patches.begin(),ground.patches.end(),[](const LocalPlane& patch){
          return patch.plane.valid&&patch.recovered;
        }));
    size_t local_surface_cells=0;
    for(const auto& patch:ground.patches) {
      local_surface_cells+=static_cast<size_t>(std::count_if(
          patch.local_surfaces.begin(),patch.local_surfaces.end(),
          [](const LocalSurface& surface){return surface.plane.valid;}));
    }
    f=output(dir/"meta.json");
    f<<"{\"schema_version\":2,\"rows\":"<<cm.rows<<",\"cols\":"<<cm.cols<<",\"resolution\":"<<cm.resolution
     <<",\"origin_x\":"<<cm.origin_x<<",\"origin_y\":"<<cm.origin_y<<",\"path_count\":"<<plan.path.size()
     <<",\"path_length\":"<<length<<",\"ground_points\":"<<ground.ground->size()<<",\"obstacle_points\":"<<ground.obstacles->size()
     <<",\"filtered_points\":"<<(stages.filtered?stages.filtered->size():0)<<",\"rejected_points\":"<<(stages.rejected?stages.rejected->size():0)
     <<",\"noise_radius\":"<<options.noise_radius<<",\"noise_min_neighbors\":"<<options.noise_min_neighbors
     <<",\"ground_voxel\":"<<options.ground.voxel_xy<<",\"ground_classification_threshold\":"<<options.ground.classification_threshold
     <<",\"ground_inlier_threshold\":"<<options.ground.inlier_threshold<<",\"inflation_enabled\":"<<(options.enable_inflation?"true":"false")
     <<",\"voxel_size\":"<<options.voxel_size<<",\"terrain_limits_enabled\":"<<(options.enable_terrain_limits?"true":"false")
     <<",\"obstacle_ground_radius\":"<<options.obstacle_ground_radius
     <<",\"ground_support_radius\":"<<options.ground.support_radius
     <<",\"low_layer_points\":"<<cloudSize(cm.low_points)<<",\"body_layer_points\":"<<cloudSize(cm.body_points)
     <<",\"high_layer_points\":"<<cloudSize(cm.high_points)<<",\"unclassified_layer_points\":"<<cloudSize(cm.unclassified_points)
     <<",\"normalized_ground_points\":"<<cloudSize(cm.normalized_ground_points)
     <<",\"removed_ghost_points\":"<<cloudSize(cm.removed_ghost_points)
     <<",\"occupied_cells\":"<<markedCells(cm.occupied)<<",\"pending_cells\":"<<markedCells(cm.unclassified)
     <<",\"recovered_ground_patches\":"<<recovered_ground_patches
     <<",\"local_surface_cells\":"<<local_surface_cells
     <<",\"ground_model\":"<<quoted("粗 RANSAC 严格种子与区域生长局部面保留实际高程；地面高度由支撑半径内真实地面点的来源面提供，ground_surface=-1 表示粗种子来源")
     <<",\"vehicle_height\":"<<options.vehicle.height<<",\"headroom\":"<<options.vehicle.headroom<<",\"has_debug_stages\":true"
     <<",\"ground_z\":[";
    for(size_t i=0;i<cm.ground_z.size();++i){if(i)f<<',';number(f,cm.ground_z[i]);}
    f<<"],\"ground_patch\":[";
    for(size_t i=0;i<cm.ground_patch.size();++i){if(i)f<<',';f<<cm.ground_patch[i];}
    f<<"],\"ground_surface\":[";
    for(size_t i=0;i<cm.ground_surface.size();++i){if(i)f<<',';f<<cm.ground_surface[i];}
    f<<"],\"reference_ground_z\":[";
    for(size_t i=0;i<cm.reference_ground_z.size();++i){if(i)f<<',';number(f,cm.reference_ground_z[i]);}
    f<<"],\"ceiling_z\":[";
    for(size_t i=0;i<cm.ceiling_z.size();++i){if(i)f<<',';number(f,cm.ceiling_z[i]);}
    f<<"],\"cost\":[";
    for(size_t i=0;i<cm.cost.size();++i){if(i)f<<',';number(f,cm.cost[i]);}
    f<<"],\"patches\":[";
    for(size_t i=0;i<ground.patches.size();++i) {
      if(i)f<<',';const auto& p=ground.patches[i];
      f<<"{\"x\":"<<p.x<<",\"y\":"<<p.y<<",\"size\":"<<p.size<<",\"valid\":"<<(p.plane.valid?"true":"false")
       <<",\"recovered\":"<<(p.plane.valid&&p.recovered?"true":"false")
       <<",\"a\":"<<p.plane.a<<",\"b\":"<<p.plane.b<<",\"c\":"<<p.plane.c
       <<",\"rms\":"<<p.plane.rms<<",\"inlier_ratio\":"<<p.plane.inlier_ratio<<",\"points\":"<<p.points<<",\"inliers\":"<<p.inliers;
      if(p.surface_resolution>0.0&&p.surface_cols>0&&p.surface_rows>0&&
         p.local_surfaces.size()==static_cast<size_t>(p.surface_cols)*p.surface_rows) {
        f<<",\"local_surface_grid\":{\"resolution\":"<<p.surface_resolution
         <<",\"cols\":"<<p.surface_cols<<",\"rows\":"<<p.surface_rows<<",\"cells\":[";
        for(size_t j=0;j<p.local_surfaces.size();++j) {
          if(j)f<<',';
          const auto& surface=p.local_surfaces[j];
          if(!surface.plane.valid) {
            f<<"null";
            continue;
          }
          f<<"{\"a\":";number(f,surface.plane.a);
          f<<",\"b\":";number(f,surface.plane.b);
          f<<",\"c\":";number(f,surface.plane.c);
          f<<",\"rms\":";number(f,surface.plane.rms);
          f<<",\"inlier_ratio\":";number(f,surface.plane.inlier_ratio);
          f<<",\"support\":"<<surface.support<<'}';
        }
        f<<"]}";
      }
      f<<'}';
    }
    f<<"]}";f.close();
    xyz(stages.raw,dir/"stage_raw.xyz");xyz(stages.voxel,dir/"stage_voxel.xyz");
    xyz(stages.filtered,dir/"stage_filtered.xyz");xyz(stages.rejected,dir/"stage_rejected.xyz");
    xyz(stages.candidates,dir/"stage_candidates.xyz");xyz(stages.ground,dir/"stage_ground.xyz");
    xyz(stages.obstacles,dir/"stage_obstacles.xyz");xyz(stages.relative,dir/"stage_relative.xyz");
    xyz(cm.low_points,dir/"layer_low.xyz");xyz(cm.body_points,dir/"layer_body.xyz");
    xyz(cm.high_points,dir/"layer_high.xyz");xyz(cm.unclassified_points,dir/"layer_unclassified.xyz");
    xyz(cm.normalized_ground_points,dir/"layer_normalized_ground.xyz");
    xyz(cm.removed_ghost_points,dir/"layer_removed_ghost.xyz");
    xyz(stages.obstacles,dir/"cloud_top.xyz");
    error.clear();return true;
  } catch(const std::exception& ex) {error=std::string("导出失败：")+ex.what();return false;}
}
} // namespace pcdnav
