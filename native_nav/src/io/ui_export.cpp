#include "pcdnav/io/ui_export.hpp"
#include "pcdnav/parallel.hpp"
#include <algorithm>
#include <array>
#include <charconv>
#include <filesystem>
#include <fstream>
#include <cstdint>
#include <cstring>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <type_traits>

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
// 大数组使用固定缓冲和原有10位有效数字，避免逐值流格式化与小块写入。
// 显式flush使写入异常仍由exportForUi统一报告，析构不执行可能抛错的写入。
class NumericBuffer {
 public:
  explicit NumericBuffer(std::ostream& output) : output_(output) {}
  void separator(char value) {
    if(size_==buffer_.size())flush();
    buffer_[size_++]=value;
  }
  void append(double value) {
    if(buffer_.size()-size_<64)flush();
    if(!std::isfinite(value)) {
      std::memcpy(buffer_.data()+size_,"null",4);size_+=4;return;
    }
    const auto result=std::to_chars(buffer_.data()+size_,buffer_.data()+buffer_.size(),
                                    value,std::chars_format::general,10);
    finishNumber(result);
  }
  void append(std::int64_t value) {
    if(buffer_.size()-size_<32)flush();
    finishNumber(std::to_chars(buffer_.data()+size_,buffer_.data()+buffer_.size(),value));
  }
  void flush() {
    output_.write(buffer_.data(),static_cast<std::streamsize>(size_));size_=0;
  }
 private:
  void finishNumber(const std::to_chars_result& result) {
    if(result.ec!=std::errc{})throw std::runtime_error("导出数值格式化失败");
    size_=static_cast<std::size_t>(result.ptr-buffer_.data());
  }
  std::ostream& output_;
  std::array<char,65536> buffer_{};
  std::size_t size_=0;
};
template<class T>
static void numberArray(std::ostream& output,const std::vector<T>& values) {
  NumericBuffer buffer(output);
  for(size_t i=0;i<values.size();++i) {
    if(i)buffer.separator(',');
    if constexpr(std::is_floating_point_v<T>)buffer.append(static_cast<double>(values[i]));
    else buffer.append(static_cast<std::int64_t>(values[i]));
  }
  buffer.flush();
}
static void point(std::ostream& f,const PathPoint& p) {
  f<<"{\"x\":";number(f,p.x);f<<",\"y\":";number(f,p.y);
  f<<",\"yaw\":";number(f,p.yaw);f<<",\"z\":";number(f,p.z);f<<'}';
}
static void points(std::ostream& f,const std::vector<PathPoint>& path) {
  f<<'[';
  for(size_t i=0;i<path.size();++i) {
    if(i) f<<',';
    point(f,path[i]);
  }
  f<<']';
}
std::string waypointChecksJson(const std::vector<WaypointCheck>& checks) {
  std::ostringstream f;f<<std::setprecision(17)<<'[';
  for(size_t i=0;i<checks.size();++i) {
    if(i)f<<',';
    const auto& check=checks[i];
    f<<"{\"requested\":";point(f,check.requested);
    f<<",\"accepted\":";point(f,check.accepted);
    f<<",\"valid\":"<<(check.valid?"true":"false")
     <<",\"requested_valid\":"<<(check.requested_valid?"true":"false")
     <<",\"explicit_yaw\":"<<(check.explicit_yaw?"true":"false")
     <<",\"low_obstacle_required\":"<<(check.low_obstacle_required?"true":"false")
     <<",\"reason\":"<<quoted(check.reason)<<",\"blocked_cells\":[";
    for(size_t j=0;j<check.blocked_cells.size();++j) {
      if(j)f<<',';
      f<<'['<<check.blocked_cells[j][0]<<','<<check.blocked_cells[j][1]<<']';
    }
    f<<"]}";
  }
  f<<']';return f.str();
}
std::string planResultJson(const PlanResult& plan) {
  std::ostringstream f;f<<std::setprecision(17);
  f<<"{\"success\":"<<(plan.success?"true":"false")<<",\"fallback\":"<<(plan.fallback?"true":"false")
   <<",\"message\":"<<quoted(plan.message)<<",\"failed_segment\":"<<plan.failed_segment
   <<",\"failed_waypoint\":"<<plan.failed_waypoint
   <<",\"low_obstacle_used\":"<<(plan.low_obstacle_used?"true":"false")
   <<",\"low_obstacle_relaxed\":"<<(plan.low_obstacle_relaxed?"true":"false")
   <<",\"preference_message\":"<<quoted(plan.preference_message)<<",\"points\":";
  points(f,plan.path);f<<",\"waypoints\":";points(f,plan.waypoints);
  f<<",\"checks\":"<<waypointChecksJson(plan.checks)<<'}';return f.str();
}
bool exportPlanForUi(const PlanResult& plan,const std::string& directory,std::string& error) {
  try {
    auto f=output(fs::u8path(directory)/"path.json");f<<planResultJson(plan);f.close();
    error.clear();return true;
  } catch(const std::exception& ex) {error=std::string("路径导出失败：")+ex.what();return false;}
}
static void xyz(const CloudPtr& cloud,const fs::path& p) {
  auto f=output(p);
  NumericBuffer buffer(f);
  if(cloud) {
    const size_t step=std::max<size_t>(1,(cloud->size()+149999)/150000);
    for(size_t i=0;i<cloud->size();i+=step) {
      const auto& q=cloud->points[i];
      if(std::isfinite(q.x)&&std::isfinite(q.y)&&std::isfinite(q.z)) {
        buffer.append(static_cast<double>(q.x));buffer.separator(' ');
        buffer.append(static_cast<double>(q.y));buffer.separator(' ');
        buffer.append(static_cast<double>(q.z));buffer.separator('\n');
      }
    }
  }
  buffer.flush();f.close();
}
static size_t cloudSize(const CloudPtr& cloud) { return cloud ? cloud->size() : 0; }
static size_t markedCells(const std::vector<uint8_t>& values) {
  return static_cast<size_t>(std::count_if(values.begin(), values.end(),
      [](uint8_t value) { return value != 0; }));
}
// 显式按小端序写入 IEEE 754 二进制位，NaN 负载保持原样，供逐格来源核查。
static void writeFloat64LittleEndian(std::ofstream& f,const std::vector<double>& values) {
  static_assert(sizeof(double)==sizeof(std::uint64_t)&&std::numeric_limits<double>::is_iec559,
                "terrain_height.bin 需要 IEEE 754 float64");
  for(const double value:values) {
    std::uint64_t bits=0;
    std::memcpy(&bits,&value,sizeof(bits));
    std::uint8_t bytes[sizeof(bits)];
    for(size_t i=0;i<sizeof(bits);++i) bytes[i]=static_cast<std::uint8_t>(bits>>(8U*i));
    f.write(reinterpret_cast<const char*>(bytes),static_cast<std::streamsize>(sizeof(bytes)));
  }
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
    if(cm.ground_model_cell.size()!=cm.region.size()||cm.ground_evidence.size()!=cm.region.size()) {
      throw std::runtime_error("地面来源图层尺寸无效");
    }
    // 外部后端的观测掩码独立于当前Costmap的规划格；有限模型高程不能据此伪造地面观测。
    size_t terrain_cells=0,terrain_observed_cells=0;
    if(ground.terrain) {
      const auto& terrain=*ground.terrain;
      if(terrain.rows<=0||terrain.cols<=0||terrain.resolution<=0||
         terrain.height.size()!=static_cast<size_t>(terrain.rows)*static_cast<size_t>(terrain.cols)||
         terrain.observed.size()!=terrain.height.size()) {
        throw std::runtime_error("后端地面模型尺寸或观测掩码无效");
      }
      terrain_cells=terrain.height.size();
      terrain_observed_cells=markedCells(terrain.observed);
      auto terrain_output=output(dir/"terrain_observed.raw");
      terrain_output.write(reinterpret_cast<const char*>(terrain.observed.data()),
                           static_cast<std::streamsize>(terrain.observed.size()));
      terrain_output.close();
      auto height_output=output(dir/"terrain_height.bin");
      writeFloat64LittleEndian(height_output,terrain.height);
      height_output.close();
    }
    // 净空来源：0未知，1原地面开放，2原有限顶面，3推断开放，4推断有限。
    std::vector<uint8_t> ceiling_known(cm.ceiling_z.size()),completion_kind(cm.ceiling_z.size(),0);
    for(size_t i=0;i<cm.ceiling_z.size();++i) {
      const double ceiling=cm.ceiling_z[i];
      ceiling_known[i]=std::isfinite(ceiling)?2:(std::isinf(ceiling)&&ceiling>0?1:0);
    }
    size_t recovered_cells=0,inferred_cells=0;
    auto f=output(dir/"ground_completion.json");f<<std::setprecision(17)<<'[';
    for(size_t i=0;i<cm.ground_completions.size();++i) {
      const auto& record=cm.ground_completions[i];
      if(record.index<0||static_cast<size_t>(record.index)>=completion_kind.size()||
          record.kind<1||record.kind>2||completion_kind[record.index])
        throw std::runtime_error("地面补全记录索引或类型无效");
      const size_t index=static_cast<size_t>(record.index);
      completion_kind[index]=record.kind;
      if(record.clearance_inferred&&ceiling_known[index])ceiling_known[index]+=2;
      if(record.kind==1)++recovered_cells;else ++inferred_cells;
      if(i)f<<',';
      f<<"{\"index\":"<<index<<",\"kind\":"<<static_cast<int>(record.kind)<<",\"source_cells\":[";
      for(size_t j=0;j<record.source_cells.size();++j){if(j)f<<',';f<<record.source_cells[j];}
      f<<"],\"source_patch\":"<<record.source_patch<<",\"source_surface\":"<<record.source_surface
       <<",\"source_model_cell\":"<<record.source_model_cell<<",\"observed_point\":";
      if(std::all_of(record.observed_point.begin(),record.observed_point.end(),[](double v){return std::isfinite(v);}))
        f<<'['<<record.observed_point[0]<<','<<record.observed_point[1]<<','<<record.observed_point[2]<<']';
      else f<<"null";
      f<<",\"max_prediction_error\":";number(f,record.max_prediction_error);
      f<<",\"max_support_distance\":";number(f,record.max_support_distance);
      f<<",\"clearance_inferred\":"<<(record.clearance_inferred?"true":"false")
       <<",\"original_ground_z\":null,\"original_ceiling_z\":null,\"ground_z\":";
      number(f,cm.ground_z[index]);f<<",\"ceiling_z\":";number(f,cm.ceiling_z[index]);f<<'}';
    }
    f<<']';f.close();
    for(const auto& item:std::vector<std::pair<std::string,const std::vector<uint8_t>*>>{
        {"ceiling_known.raw",&ceiling_known},{"completion_kind.raw",&completion_kind}}) {
      f=output(dir/item.first);
      f.write(reinterpret_cast<const char*>(item.second->data()),static_cast<std::streamsize>(item.second->size()));f.close();
    }
    if(!exportPlanForUi(plan,directory,error))return false;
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
    const std::string backend_id=ground.backend_id.empty()?options.ground_backend:ground.backend_id;
    const std::string backend_label=ground.backend_label.empty()?backend_id:ground.backend_label;
    if(cm.non_low_ceiling_z.size()!=cm.region.size()) {
      throw std::runtime_error("排除低障后的净空图层尺寸无效");
    }
    std::vector<uint8_t> non_low_ceiling_known(cm.non_low_ceiling_z.size(),0);
    for(size_t i=0;i<cm.non_low_ceiling_z.size();++i) {
      const double ceiling=cm.non_low_ceiling_z[i];
      non_low_ceiling_known[i]=std::isfinite(ceiling)?2:
          (std::isinf(ceiling)&&ceiling>0?1:0);
    }
    for(const auto& record:cm.ground_completions) {
      if(record.clearance_inferred&&record.index>=0&&
         static_cast<size_t>(record.index)<non_low_ceiling_known.size()&&
         non_low_ceiling_known[record.index]) {
        non_low_ceiling_known[record.index]+=2;
      }
    }
    auto non_low_known_output=output(dir/"non_low_ceiling_known.raw");
    non_low_known_output.write(reinterpret_cast<const char*>(non_low_ceiling_known.data()),
                               static_cast<std::streamsize>(non_low_ceiling_known.size()));
    non_low_known_output.close();
    const std::string ground_model=backend_id=="local"
        ? "粗 RANSAC 种子与区域生长保留局部高程；补全记录区分真实点回收和有界缺口推断，净空推断单独标记；ground_surface=-1表示粗种子来源"
        : backend_id=="grid_map"
            ? "grid_map 原生高程模型；terrain_observed.raw 标记原始点支撑，有限模型值本身不代表可通行地面"
            : "CSF 原生布料地形模型；terrain_observed.raw 标记原始点支撑，模拟面未观测处不代表可通行地面";
    f=output(dir/"meta.json");
    f<<"{\"schema_version\":2,\"rows\":"<<cm.rows<<",\"cols\":"<<cm.cols<<",\"resolution\":"<<cm.resolution
     <<",\"origin_x\":"<<cm.origin_x<<",\"origin_y\":"<<cm.origin_y<<",\"path_count\":"<<plan.path.size()
     <<",\"source_grid\":{\"enabled\":"<<(cm.source_grid?"true":"false")
     <<",\"origin_x\":"<<cm.source_origin_x<<",\"origin_y\":"<<cm.source_origin_y
     <<",\"col_offset\":"<<cm.source_col_offset<<",\"row_offset\":"<<cm.source_row_offset<<'}'
     <<",\"path_length\":"<<length<<",\"ground_points\":"<<ground.ground->size()<<",\"obstacle_points\":"<<ground.obstacles->size()
     <<",\"filtered_points\":"<<(stages.filtered?stages.filtered->size():0)<<",\"rejected_points\":"<<(stages.rejected?stages.rejected->size():0)
     <<",\"noise_radius\":"<<options.noise_radius<<",\"noise_min_neighbors\":"<<options.noise_min_neighbors
     <<",\"ground_voxel\":"<<options.ground.voxel_xy<<",\"ground_classification_threshold\":"<<options.ground.classification_threshold
     <<",\"ground_inlier_threshold\":"<<options.ground.inlier_threshold<<",\"inflation_enabled\":"<<(options.enable_inflation?"true":"false")
     <<",\"voxel_size\":"<<options.voxel_size<<",\"terrain_limits_enabled\":"<<(options.enable_terrain_limits?"true":"false")
      <<",\"obstacle_ground_radius\":"<<options.obstacle_ground_radius
      <<",\"ground_support_radius\":"<<options.ground.support_radius
      <<",\"backend_id\":"<<quoted(backend_id)<<",\"backend_label\":"<<quoted(backend_label)
      <<",\"backend_revision\":"<<quoted(ground.backend_revision)
      <<",\"backend_parameters\":{";
    if(backend_id=="grid_map") {
      f<<"\"cluster_tolerance\":"<<options.grid_cluster_tolerance
       <<",\"min_cluster_points\":"<<options.grid_min_cluster_points;
    } else if(backend_id=="csf") {
      f<<"\"resolution\":"<<options.csf_resolution<<",\"threshold\":"<<options.csf_threshold
       <<",\"rigidness\":"<<options.csf_rigidness<<",\"iterations\":"<<options.csf_iterations
       <<",\"slope_smoothing\":"<<(options.csf_slope_smoothing?"true":"false");
    } else {
      f<<"\"voxel_xy\":"<<options.ground.voxel_xy<<",\"inlier_threshold\":"<<options.ground.inlier_threshold
       <<",\"classification_threshold\":"<<options.ground.classification_threshold
       <<",\"support_radius\":"<<options.ground.support_radius;
    }
    f<<'}'
      <<",\"pipeline_parameters\":{"
      <<"\"groundBackend\":"<<quoted(backend_id)
      <<",\"voxel\":"<<options.voxel_size
      <<",\"noiseFilterEnabled\":"<<(options.enable_noise_filter?"true":"false")
      <<",\"noiseRadius\":"<<options.noise_radius
      <<",\"noiseNeighbors\":"<<options.noise_min_neighbors
      <<",\"processingThreads\":"<<options.processing_threads
      <<",\"postNoiseEnabled\":"<<(options.enable_post_noise_filter?"true":"false")
      <<",\"postNoiseRadius\":"<<options.post_noise_radius
      <<",\"postNoiseNeighbors\":"<<options.post_noise_min_neighbors
      <<",\"normalizeMaxCells\":"<<options.normalize_max_cells
      <<",\"normalizeMaxPoints\":"<<options.normalize_max_points
      <<",\"normalizeMaxDepth\":"<<options.normalize_max_depth
      <<",\"normalizeMinNeighbors\":"<<options.normalize_min_neighbors
      <<",\"ghostMaxCells\":"<<options.ghost_max_cells
      <<",\"ghostMaxPoints\":"<<options.ghost_max_points
      <<",\"ghostMaxDepth\":"<<options.ghost_max_depth
      <<",\"ghostMinNeighbors\":"<<options.ghost_min_neighbors
      <<",\"ghostMeanNeighbors\":"<<options.ghost_mean_neighbors
      <<",\"completionMaxCells\":"<<options.completion_max_cells
      <<",\"completionMaxSpan\":"<<options.completion_max_span
      <<",\"groundVoxel\":"<<options.ground.voxel_xy
      <<",\"groundLowPercentile\":"<<options.ground.low_percentile
      <<",\"groundInlier\":"<<options.ground.inlier_threshold
      <<",\"groundMinNormalZ\":"<<options.ground.min_normal_z
      <<",\"groundMaxRms\":"<<options.ground.max_rms
      <<",\"ransacIters\":"<<options.ground.iterations
      <<",\"minInliers\":"<<options.ground.min_inliers
      <<",\"minInlierRatio\":"<<options.ground.min_inlier_ratio
      <<",\"minCoverageRatio\":"<<options.ground.min_coverage_ratio
      <<",\"groundClusterTolerance\":"<<options.ground.cluster_tolerance
      <<",\"localSurfaceGrowthEnabled\":"<<(options.ground.enable_surface_growth?"true":"false")
      <<",\"fragmentFilterEnabled\":"<<(options.enable_fragment_filter?"true":"false")
      <<",\"gridClusterTolerance\":"<<options.grid_cluster_tolerance
      <<",\"gridMinClusterPoints\":"<<options.grid_min_cluster_points
      <<",\"csfResolution\":"<<options.csf_resolution
      <<",\"csfThreshold\":"<<options.csf_threshold
      <<",\"csfRigidness\":"<<options.csf_rigidness
      <<",\"csfIterations\":"<<options.csf_iterations
      <<",\"csfSlopeSmoothing\":"<<(options.csf_slope_smoothing?"true":"false")
      <<",\"resolution\":"<<options.resolution
      <<",\"groundClassify\":"<<options.ground.classification_threshold
      <<",\"supportRadius\":"<<options.ground.support_radius
      <<",\"obstacleGroundRadius\":"<<options.obstacle_ground_radius
      <<",\"minPointsPerCell\":"<<options.min_points_per_cell
      <<",\"terrainLimits\":"<<(options.enable_terrain_limits?"true":"false")
      <<",\"maxStep\":"<<options.ground.max_step
      <<",\"inflate\":"<<(options.enable_inflation?"true":"false")
      <<",\"groundNormalizationEnabled\":"<<(options.enable_ground_normalization?"true":"false")
      <<",\"groundGhostRemovalEnabled\":"<<(options.enable_ground_ghost_removal?"true":"false")
      <<",\"groundCompletion\":"<<(options.enable_ground_completion?"true":"false")<<'}'
      <<",\"low_layer_points\":"<<cloudSize(cm.low_points)<<",\"body_layer_points\":"<<cloudSize(cm.body_points)
     <<",\"high_layer_points\":"<<cloudSize(cm.high_points)<<",\"unclassified_layer_points\":"<<cloudSize(cm.unclassified_points)
     <<",\"non_ground_before_noise_points\":"<<cloudSize(ground.obstacles_before_noise)
     <<",\"post_noise_rejected_points\":"<<cloudSize(ground.post_noise_rejected)
     <<",\"fragment_candidate_attempts\":"<<ground.fragment_candidate_attempts
     <<",\"fragment_rejected_points\":"<<cloudSize(ground.fragment_rejected)
     <<",\"fragment_rejection_reason\":"<<quoted("完整负残差小簇，无半径拒点连接证据，地面支撑一致且原残影完整审核已通过")
     <<",\"ground_separation_ms\":"<<ground.separation_ms<<",\"post_noise_ms\":"<<ground.post_noise_ms
     <<",\"processing_threads\":"<<processingThreadCount(options.processing_threads)
     <<",\"normalized_ground_points\":"<<cloudSize(cm.normalized_ground_points)
     <<",\"removed_ghost_points\":"<<cloudSize(cm.removed_ghost_points)
     <<",\"occupied_cells\":"<<markedCells(cm.occupied)<<",\"pending_cells\":"<<markedCells(cm.unclassified)
     <<",\"recovered_ground_patches\":"<<recovered_ground_patches
     <<",\"local_surface_cells\":"<<local_surface_cells
     <<",\"ground_completion_enabled\":"<<(options.enable_ground_completion?"true":"false")
      <<",\"ground_completion_cells\":"<<cm.ground_completions.size()<<",\"ground_recovered_cells\":"<<recovered_cells
      <<",\"ground_inferred_cells\":"<<inferred_cells
      <<",\"ground_model\":"<<quoted(ground_model)<<",\"model_points\":"<<cloudSize(ground.model_points)
      <<",\"ground_source_encoding\":"<<quoted(backend_id=="local"?"ground_patch/ground_surface 为局部平面来源":"ground_patch=-1 表示非局部RANSAC；terrain_observed.raw 为原始点支撑")
      <<",\"ground_evidence_encoding\":"<<quoted("0无地面；1同格且同来源的观测模型；2有限邻域模型支撑或经审核的真实点回收（具体回收点见ground_completions）；3封闭小孔推断")
      <<",\"terrain_cells\":"<<terrain_cells<<",\"terrain_observed_cells\":"<<terrain_observed_cells;
    if(ground.terrain) {
      const auto& terrain=*ground.terrain;
      f<<",\"terrain_geometry\":{\"rows\":"<<terrain.rows<<",\"cols\":"<<terrain.cols
        <<",\"origin_x\":"<<terrain.origin_x<<",\"origin_y\":"<<terrain.origin_y
        <<",\"resolution\":"<<terrain.resolution<<'}'
        <<",\"terrain_height_encoding\":{\"file\":\"terrain_height.bin\",\"scalar\":\"float64\",\"byte_order\":\"little-endian\",\"layout\":\"row-major\",\"nan\":\"preserved\"}";
    } else f<<",\"terrain_geometry\":null,\"terrain_height_encoding\":null";
    f
      <<",\"vehicle_height\":"<<options.vehicle.height<<",\"headroom\":"<<options.vehicle.headroom<<",\"has_debug_stages\":true"
     <<",\"ground_z\":[";
    numberArray(f,cm.ground_z);
    f<<"],\"ground_patch\":[";
    numberArray(f,cm.ground_patch);
    f<<"],\"ground_surface\":[";
    numberArray(f,cm.ground_surface);
    f<<"],\"ground_model_cell\":[";
    numberArray(f,cm.ground_model_cell);
    f<<"],\"ground_evidence\":[";
    numberArray(f,cm.ground_evidence);
    f<<"],\"reference_ground_z\":[";
    numberArray(f,cm.reference_ground_z);
    f<<"],\"ceiling_z\":[";
    numberArray(f,cm.ceiling_z);
    f<<"],\"non_low_ceiling_z\":[";
    numberArray(f,cm.non_low_ceiling_z);
    f<<"],\"cost\":[";
    numberArray(f,cm.cost);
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
    xyz(ground.obstacles_before_noise,dir/"stage_obstacles_before_noise.xyz");
    xyz(ground.post_noise_rejected,dir/"stage_post_noise_rejected.xyz");
    xyz(ground.fragment_rejected,dir/"stage_fragment_rejected.xyz");
    auto audit=output(dir/"refinement_stages.json");audit<<'[';
    for(size_t i=0;i<cm.refinement_stages.size();++i) {
      const auto& record=cm.refinement_stages[i];if(i) audit<<',';
      audit<<"{\"stage\":"<<quoted(record.stage)<<",\"elapsed_ms\":"<<record.elapsed_ms
           <<",\"skipped\":"<<(record.skipped?"true":"false")
           <<",\"input_count\":"<<record.input_count<<",\"output_count\":"<<record.output_count
           <<",\"input_kind\":"<<quoted(record.input_kind)<<",\"output_kind\":"<<quoted(record.output_kind);
      for(const auto& metric:record.metrics) audit<<','<<quoted(metric.first)<<':'<<metric.second;
      audit<<'}';
    }
    audit<<']';
    xyz(ground.model_points,dir/"stage_model.xyz");
    xyz(cm.low_points,dir/"layer_low.xyz");xyz(cm.body_points,dir/"layer_body.xyz");
    xyz(cm.high_points,dir/"layer_high.xyz");xyz(cm.unclassified_points,dir/"layer_unclassified.xyz");
    xyz(cm.normalized_ground_points,dir/"layer_normalized_ground.xyz");
    xyz(cm.removed_ghost_points,dir/"layer_removed_ghost.xyz");
    xyz(stages.obstacles,dir/"cloud_top.xyz");
    error.clear();return true;
  } catch(const std::exception& ex) {error=std::string("导出失败：")+ex.what();return false;}
}
} // namespace pcdnav
