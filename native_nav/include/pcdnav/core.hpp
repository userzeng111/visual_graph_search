#pragma once
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>
namespace pcdnav {
struct NativeOutput;
using PointT=pcl::PointXYZ;
using CloudT=pcl::PointCloud<PointT>;
using CloudPtr=CloudT::Ptr;
constexpr double missingHeight=std::numeric_limits<double>::quiet_NaN();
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
  std::int64_t separation_ms=0,post_noise_ms=0;
  std::shared_ptr<TerrainRaster> terrain;
  CloudPtr model_points{new CloudT}; // 外部算法的高程/模拟面，地图绝对XYZ。
  std::string backend_id="local",backend_label="自实现局部平面",backend_revision;
};
// 区域摘要：0 可通行，1 致命，2 低障，3 高空，4 膨胀，5 未知，6 地形超限，7 已占据高度待定。
// layer_mask 的第 n 位对应区域 n；bit5 仅表示空的未知空间，bit7 表示已观测实体但高度待定。
struct GroundCompletion {
  int index=-1;
  uint8_t kind=0; // 1：真实近地点支撑回收；2：封闭小孔推断。
  std::vector<int> source_cells;
  std::array<double,3> observed_point{missingHeight,missingHeight,missingHeight};
  int source_patch=-1,source_surface=-1;
  int source_model_cell=-1; // 外部高程模型来源，不冒充自实现平面块。
  // 邻面在同一目标XY处的预测相对最终采用高度的最大偏差；距离也在XY平面计算。
  double max_prediction_error=0,max_support_distance=0;
  bool clearance_inferred=true;
};
struct PipelineStageRecord {
  std::string stage;
  std::int64_t elapsed_ms=0;
  bool skipped=false;
  std::size_t input_count=0,output_count=0;
  std::string input_kind="points",output_kind="points";
  std::vector<std::pair<std::string,std::size_t>> metrics;
};
struct Costmap {
  std::vector<PipelineStageRecord> refinement_stages;
  int rows=0,cols=0;
  double origin_x=0,origin_y=0,resolution=.2;
  std::vector<uint8_t> region,base_region,lethal,inflated,layer_mask,unclassified,occupied;
  // ground_z 代表地面支撑或有明确ground_completions证据的已批准小孔推断。
  // reference_ground_z 仅供障碍相对高度分类，不能单独放行未知格。
  std::vector<double> ground_z,reference_ground_z,ceiling_z,cost;
  // 低障条件通行时的净空：仅排除已分类低障，仍保留车体/高空最低点。
  // NaN表示缺测，正无穷表示有可信地面且没有其他高度实体；不修改原ceiling_z。
  std::vector<double> non_low_ceiling_z;
  // 实测地面的来源面；ground_surface=-1 表示严格粗RANSAC种子。
  // 纯孔洞推断两者保持-1，其来源只记录在ground_completions中，不能冒充实测种子。
  std::vector<int> ground_patch,ground_surface;
  std::vector<int> ground_model_cell;
  // 0无地面，1同格同来源观测模型，2有限邻域模型或真实点回收，3经审核小孔推断。
  std::vector<uint8_t> ground_evidence;
  // 仅补原ground_z/ceiling_z均为NaN的纯未知格；记录可还原原缺测，不充当后续种子。
  std::vector<GroundCompletion> ground_completions;
  CloudPtr low_points{new CloudT},body_points{new CloudT},high_points{new CloudT};
  CloudPtr unclassified_points{new CloudT};
  // 原始点坐标不变；仅记录由小型近地待定分量恢复为可靠地面背景的观测。
  CloudPtr normalized_ground_points{new CloudT};
  // 原始点坐标不变；仅记录被严格小分量规则判为残影并从代价图移除的观测。
  CloudPtr removed_ghost_points{new CloudT};
  bool inBounds(int r,int c) const { return r>=0 && c>=0 && r<rows && c<cols; }
  int index(int r,int c) const { return r*cols+c; }
  bool isLethal(int r,int c) const { return !inBounds(r,c)||lethal[index(r,c)]!=0; }
  bool isFree(int r,int c,bool use_inflated=true) const {
    if (!inBounds(r,c)) return false;
    auto i=index(r,c);
    return !lethal[i]&&(!use_inflated||!inflated[i])&&std::isfinite(ground_z[i]);
  }
  void worldToCell(double x,double y,int& r,int& c) const {
    c=static_cast<int>(std::floor((x-origin_x)/resolution));
    r=static_cast<int>(std::floor((y-origin_y)/resolution));
  }
  void cellToWorld(int r,int c,double& x,double& y) const {
    x=origin_x+(c+.5)*resolution;y=origin_y+(r+.5)*resolution;
  }
  double groundAt(double x,double y) const {
    int r,c;worldToCell(x,y,r,c);
    return inBounds(r,c)?ground_z[index(r,c)]:missingHeight;
  }
};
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
  // 分离后只在非地面点中查询邻居，保留地面支撑与原始地图范围。
  bool enable_post_noise_filter=true;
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
struct PathPoint { double x=0,y=0,yaw=0,z=0; };
enum class LowObstaclePolicy { PreferAvoid, Forbid, Allow };
struct PlannerOptions {
  std::string planner="hybrid";
  LowObstaclePolicy low_obstacle_policy=LowObstaclePolicy::PreferAvoid;
  bool allow_reverse=false,smooth=true;
  int heading_bins=48,max_expansions=150000;
  double step_size=.35,time_limit_s=6,goal_tolerance=.3,snap_distance=2;
};
struct WaypointCheck {
  // requested 的 yaw 是用于预览的偏好朝向，是否由用户指定以 explicit_yaw 为准。
  PathPoint requested,accepted;
  bool valid=false,requested_valid=false,explicit_yaw=false;
  bool low_obstacle_required=false; // 接受位姿仅在允许低障时有效，不等同无障碍。
  std::string reason;
  std::vector<std::array<int,2>> blocked_cells; // 原始足迹冲突格，按行、列记录。
};
struct PlanResult {
  bool success=false,fallback=false;
  bool low_obstacle_used=false,low_obstacle_relaxed=false;
  std::string preference_message; // 优先避让阶段的失败/预算原因，不能冒称全图无路。
  std::string message;
  int failed_segment=-1,failed_waypoint=-1;
  std::vector<PathPoint> path,waypoints;
  std::vector<WaypointCheck> checks;
};
CloudPtr loadPcd(const std::string& path);
CloudPtr voxelDownsample(const CloudPtr& in,double leaf);
CloudPtr removeIsolatedPoints(const CloudPtr& in,double radius,int min_neighbors,CloudPtr& rejected,
                             int threads=0,std::vector<int>* kept_indices=nullptr);
void filterNonGroundPoints(GroundResult& ground,const PipelineOptions& options);
GroundResult fitLocalGround(const CloudPtr& cloud,const GroundOptions& options,int threads=0);
GroundResult extractGround(const CloudPtr& cloud,const PipelineOptions& options);
class CostmapAdapter {
 public:
  static Costmap convert(const CloudPtr& cloud,const GroundResult& ground,const PipelineOptions& options);
};
Costmap buildLocalCostmap(const CloudPtr& cloud,const GroundResult& ground,const PipelineOptions& options);
bool isPoseFree(const Costmap& cm,const Vehicle& vehicle,const PathPoint& pose);
std::vector<PathPoint> planGridAStar(const Costmap& cm,double sx,double sy,double gx,double gy);
// 自动端点只从可容纳整车任意朝向的保守区域选取；航向仍留空，由调用方按相邻点推导。
bool autoGoals(const Costmap& cm,const Vehicle& vehicle,PathPoint& start,PathPoint& goal);
std::vector<WaypointCheck> checkWaypoints(const Costmap& cm,const Vehicle& vehicle,const std::vector<PathPoint>& waypoints,const PlannerOptions& options);
PlanResult planWaypoints(const Costmap& cm,const Vehicle& vehicle,const std::vector<PathPoint>& waypoints,const PlannerOptions& options);
using PipelineStageCallback=std::function<void(const PipelineStageRecord&)>;
struct DebugStages {
  CloudPtr raw,voxel,filtered,rejected,candidates,ground,obstacles,relative;
  CloudPtr obstacles_before_noise,post_noise_rejected;
};
DebugStages preparePointCloud(const CloudPtr& input,const PipelineOptions& options,
                              const std::vector<double>& roi={},
                              const PipelineStageCallback& on_stage={});
// 各阶段保留地图坐标，支持离屏截图。
struct VtkScene {
  CloudPtr cloud,highlight,rejected;
  const std::vector<LocalPlane>* patches=nullptr;
  const Costmap* costmap=nullptr;
  const std::vector<PathPoint>* path=nullptr;
  const Vehicle* vehicle=nullptr;
  bool top_view=false;
  bool ground_completion=false;
};
void showVtk(const VtkScene& scene,const std::string& title,const std::string& screenshot="",bool interactive=true);
void showEmbeddedVtk(const DebugStages& stages,const GroundResult& ground,const Costmap& cm,const std::vector<PathPoint>& path,const PlanResult& plan,const PipelineOptions& options,const PlannerOptions& planner,const std::string& title,const std::string& frame_path);
// 仅显示上游原生输出；不构建代价地图，也不提供车辆检查或路径规划。
void showEmbeddedNativeVtk(const NativeOutput& output,const std::string& title,const std::string& frame_path);
std::string waypointChecksJson(const std::vector<WaypointCheck>& checks);
std::string planResultJson(const PlanResult& plan);
bool exportPlanForUi(const PlanResult& plan,const std::string& directory,std::string& error);
bool exportForUi(const Costmap& cm,const PlanResult& plan,const GroundResult& ground,const DebugStages& stages,const PipelineOptions& options,const std::string& directory,std::string& error);
} // namespace pcdnav
