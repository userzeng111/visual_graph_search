#include "pcdnav/io/cli.hpp"
#include "pcdnav/model/point_cloud.hpp"
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <ostream>
#include <sstream>
#include <stdexcept>

namespace pcdnav {
namespace fs=std::filesystem;
namespace {
static double numeric(const std::string& s,const std::string& key) {
  size_t n=0;double v;
  try {v=std::stod(s,&n);}catch(...){throw std::runtime_error("参数不是有效数值："+key);}
  if(n!=s.size()||!std::isfinite(v))throw std::runtime_error("参数不是有限数值："+key);
  return v;
}
static std::vector<double> values(const std::string& s,const std::string& key) {
  std::vector<double> v;std::istringstream in(s);std::string part;
  while(std::getline(in,part,','))v.push_back(numeric(part,key));
  if(s.empty()||s.back()==',')throw std::runtime_error("参数格式错误："+key);
  return v;
}
static PathPoint pose(const std::string& s,const std::string& key) {
  auto v=values(s,key);if(v.size()<2||v.size()>3)throw std::runtime_error(key+" 格式应为 x,y 或 x,y,yaw");
  return {v[0],v[1],v.size()==3?v[2]:missingHeight,0};
}
}

void printUsage(std::ostream& output) {
  output<<"离线点云代价地图与车辆规划（C++/PCL/VTK）\n"
    <<"pcdnav_cli --pcd 地图.pcd [--export-dir 目录] [--mode full|debug]\n"
    <<"  默认仅建图；--start x,y[,yaw] --goal x,y[,yaw] 或 --auto-goals 执行规划\n"
    <<"  --via x,y 可重复；--planner hybrid|grid；--allow-reverse；--no-smooth\n"
    <<"  --resolution 0.2 --voxel 0（默认关闭） --noise-radius 0.35 --noise-min-neighbors 3\n"
    <<"  --no-noise 关闭半径离群点滤波；--no-local-surface-growth 保留严格粗平面种子\n"
    <<"  --threads 0 自动最多8线程，1串行；--no-post-noise 关闭分离后非地面去噪\n"
    <<"  --post-noise-radius 0.35 --post-noise-min-neighbors 3（不计自身及地面）\n"
    <<"  --no-fragment-filter 关闭有实测地面包围证据的负残差小簇审核\n"
    <<"  --normalize-max-cells 4 --normalize-max-points 12 --normalize-max-depth 0.12 --normalize-min-neighbors 5\n"
    <<"  --ghost-max-cells 4 --ghost-max-points 12 --ghost-max-depth 0.18 --ghost-min-neighbors 4 --ghost-mean-neighbors 5\n"
    <<"  --completion-max-cells 9 --completion-max-span 1；审核参数仅收紧现行范围\n"
    <<"  --no-ground-normalization --no-ground-ghost-removal 分别关闭近地归一和小残影移除\n"
    <<"  --ground-voxel 6 --ground-inlier 0.12 --ground-classify 0.06\n"
    <<"  --min-inlier-ratio 0.5 --min-coverage-ratio 0.2 --ground-cluster-tolerance 0.4\n"
    <<"  --ground-backend local|grid_map|csf（默认 local）\n"
    <<"  --native-output 原始完整PCD按开源默认参数输出高程/分割，不构建车辆代价地图\n"
    <<"  --grid-cluster-tolerance 0.15 --grid-min-cluster-points 2\n"
    <<"  --csf-resolution 0.5 --csf-threshold 0.12 --csf-rigidness 2 --csf-iterations 500\n"
    <<"  --csf-no-slope-smoothing 禁用 CSF 坡面后处理\n"
    <<"  --ground-min-normal-z 0.92 --ground-max-rms 0.08 --max-step 0.2 --support-radius 0.35\n"
    <<"  --vehicle 2,1,1.5,0.5（长,宽,高,顶部余量） --safety-margin 0.2 --min-turn-radius 4\n"
    <<"  --debug-vtk（同 --debug）逐步弹窗；--screenshots 目录 保存各阶段 PNG\n"
    <<"  --embedded-view --export-dir 目录 主程序内嵌交互视图（管道控制，不弹窗）\n"
    <<"  --save-png 地图.png 保存俯视图；--inspect x,y 在图中显示固定车体\n"
    <<"  --inflate 显式启用代价地图膨胀；默认使用车辆足迹检查，不膨胀\n"
    <<"  --terrain-limits 显式启用旧版地形台阶限制；--obstacle-ground-radius 3.0\n"
    <<"  局部面保留起伏；有证据的内部小缺口可补全并独立标记，边缘未知仍不可通行\n"
    <<"  --no-ground-completion 禁用真实点回收与内部小缺口补全，供同地图对照\n"
    <<"  --costmap-only 仅建图；--maps-dir 目录 [--map-name 文件名] 选择离线地图\n"
    <<"  --roi xmin,ymin,xmax,ymax 可选离线局部区域\n";
}
PipelineRequest parseCommandLine(int argc,char** argv) {
  PipelineRequest request;
  auto& opt = request.opt;
  auto& planner = request.planner;
  auto& pcd = request.pcd;
  auto& maps = request.maps;
  auto& name = request.name;
  auto& out = request.out;
  auto& shots = request.shots;
  auto& png = request.png;
  auto& debug = request.debug;
  auto& embedded = request.embedded;
  auto& auto_goals = request.auto_goals;
  auto& cost_only = request.cost_only;
  auto& has_start = request.has_start;
  auto& has_goal = request.has_goal;
  auto& has_inspect = request.has_inspect;
  auto& native_output = request.native_output;
  auto& start = request.start;
  auto& goal = request.goal;
  auto& inspect = request.inspect;
  auto& via = request.via;
  auto& roi = request.roi;
    for(int i=1;i<argc;++i) {
      std::string a=argv[i];auto next=[&](){if(++i>=argc)throw std::runtime_error("缺少参数值："+a);return std::string(argv[i]);};
      auto num=[&](){return numeric(next(),a);};
      auto integer=[&](int minimum=1){double v=num();if(v<minimum||v>10000000||std::floor(v)!=v)throw std::runtime_error(a+(minimum==0?" 必须是非负整数":" 必须是正整数"));return static_cast<int>(v);};
      if(a=="--help"||a=="-h"){request.help=true;return request;}
      else if(a=="--pcd")pcd=next();else if(a=="--maps-dir")maps=next();else if(a=="--map-name")name=next();
      else if(a=="--export-dir")out=next();else if(a=="--screenshots")shots=next();else if(a=="--save-png")png=next();
      else if(a=="--mode"){auto m=next();if(m!="debug"&&m!="full")throw std::runtime_error("模式必须是 full 或 debug");debug=m=="debug";}
      else if(a=="--debug-vtk"||a=="--debug")debug=true;
      else if(a=="--embedded-view")embedded=true;
      else if(a=="--native-output")native_output=true;
      else if(a=="--no-show"){} // 兼容离线入口，默认不弹窗；显式调试仍显示 VTK。
      else if(a=="--costmap-only")cost_only=true;
      else if(a=="--auto-goals")auto_goals=true;
      else if(a=="--start"){start=pose(next(),a);has_start=true;}
      else if(a=="--goal"){goal=pose(next(),a);has_goal=true;}
      else if(a=="--via")via.push_back(pose(next(),a));
      else if(a=="--inspect"){inspect=pose(next(),a);has_inspect=true;}
      else if(a=="--roi"){roi=values(next(),a);if(roi.size()!=4||roi[0]>=roi[2]||roi[1]>=roi[3])throw std::runtime_error("局部范围应为 xmin,ymin,xmax,ymax");}
      else if(a=="--resolution")opt.resolution=num();else if(a=="--voxel")opt.voxel_size=num();
      else if(a=="--noise-radius")opt.noise_radius=num();else if(a=="--noise-min-neighbors")opt.noise_min_neighbors=integer();
      else if(a=="--threads")opt.processing_threads=integer(0);
      else if(a=="--no-post-noise")opt.enable_post_noise_filter=false;
      else if(a=="--no-fragment-filter")opt.enable_fragment_filter=false;
      else if(a=="--normalize-max-cells")opt.normalize_max_cells=integer();
      else if(a=="--normalize-max-points")opt.normalize_max_points=integer();
      else if(a=="--normalize-max-depth")opt.normalize_max_depth=num();
      else if(a=="--normalize-min-neighbors")opt.normalize_min_neighbors=integer();
      else if(a=="--ghost-max-cells")opt.ghost_max_cells=integer();
      else if(a=="--ghost-max-points")opt.ghost_max_points=integer();
      else if(a=="--ghost-max-depth")opt.ghost_max_depth=num();
      else if(a=="--ghost-min-neighbors")opt.ghost_min_neighbors=integer();
      else if(a=="--ghost-mean-neighbors")opt.ghost_mean_neighbors=integer();
      else if(a=="--completion-max-cells")opt.completion_max_cells=integer();
      else if(a=="--completion-max-span")opt.completion_max_span=num();
      else if(a=="--post-noise-radius")opt.post_noise_radius=num();
      else if(a=="--post-noise-min-neighbors")opt.post_noise_min_neighbors=integer();
      else if(a=="--ground-voxel")opt.ground.voxel_xy=num();else if(a=="--ground-inlier")opt.ground.inlier_threshold=num();
      else if(a=="--ground-classify"||a=="--classification-threshold")opt.ground.classification_threshold=num();
      else if(a=="--min-inlier-ratio")opt.ground.min_inlier_ratio=num();
      else if(a=="--min-coverage-ratio")opt.ground.min_coverage_ratio=num();
      else if(a=="--ground-cluster-tolerance"||a=="--cluster-tolerance")opt.ground.cluster_tolerance=num();
       else if(a=="--ground-low-percentile")opt.ground.low_percentile=num();
       else if(a=="--ground-min-normal-z")opt.ground.min_normal_z=num();else if(a=="--ground-max-rms")opt.ground.max_rms=num();
       else if(a=="--max-step")opt.ground.max_step=num();else if(a=="--support-radius")opt.ground.support_radius=num();
       else if(a=="--ransac-iters")opt.ground.iterations=integer();else if(a=="--min-inliers")opt.ground.min_inliers=integer();
       else if(a=="--ground-backend")opt.ground_backend=next();
       else if(a=="--grid-cluster-tolerance")opt.grid_cluster_tolerance=num();
       else if(a=="--grid-min-cluster-points")opt.grid_min_cluster_points=integer();
       else if(a=="--csf-resolution")opt.csf_resolution=num();
       else if(a=="--csf-threshold")opt.csf_threshold=num();
       else if(a=="--csf-rigidness")opt.csf_rigidness=integer();
       else if(a=="--csf-iterations")opt.csf_iterations=integer();
       else if(a=="--csf-no-slope-smoothing")opt.csf_slope_smoothing=false;
       else if(a=="--min-points"){opt.min_points_per_cell=integer();if(opt.min_points_per_cell>65535)throw std::runtime_error("每格最小点数不得超过 65535");}
      else if(a=="--inflate")opt.enable_inflation=true;
      else if(a=="--terrain-limits")opt.enable_terrain_limits=true;
      else if(a=="--no-ground-completion")opt.enable_ground_completion=false;
      else if(a=="--no-noise")opt.enable_noise_filter=false;
      else if(a=="--no-local-surface-growth")opt.ground.enable_surface_growth=false;
      else if(a=="--no-ground-normalization")opt.enable_ground_normalization=false;
      else if(a=="--no-ground-ghost-removal")opt.enable_ground_ghost_removal=false;
      else if(a=="--obstacle-ground-radius")opt.obstacle_ground_radius=num();
      else if(a=="--vehicle"){auto v=values(next(),a);if(v.size()!=4)throw std::runtime_error("车辆参数应为 长,宽,高,顶部余量");opt.vehicle.length=v[0];opt.vehicle.width=v[1];opt.vehicle.height=v[2];opt.vehicle.headroom=v[3];}
      else if(a=="--length")opt.vehicle.length=num();else if(a=="--width")opt.vehicle.width=num();else if(a=="--height")opt.vehicle.height=num();
      else if(a=="--headroom")opt.vehicle.headroom=num();else if(a=="--safety-margin")opt.vehicle.safety_margin=num();
      else if(a=="--wheelbase")opt.vehicle.wheelbase=num();else if(a=="--min-turn-radius")opt.vehicle.min_turn_radius=num();
      else if(a=="--planner")planner.planner=next();else if(a=="--allow-reverse")planner.allow_reverse=true;
      else if(a=="--no-smooth")planner.smooth=false;else if(a=="--time-limit")planner.time_limit_s=num();
      else if(a=="--max-expansions")planner.max_expansions=integer();else if(a=="--heading-bins")planner.heading_bins=integer();
      else if(a=="--step-size")planner.step_size=num();else if(a=="--goal-tolerance")planner.goal_tolerance=num();else if(a=="--snap-distance")planner.snap_distance=num();
      else throw std::runtime_error("未知参数："+a);
    }
    if(opt.resolution<=0||opt.voxel_size<0||opt.noise_radius<=0||opt.noise_min_neighbors<1||opt.obstacle_ground_radius<=0||opt.ground.voxel_xy<=0||opt.ground.inlier_threshold<=0||opt.ground.classification_threshold<=0||opt.ground.min_inlier_ratio<=0||opt.ground.min_inlier_ratio>1||opt.ground.min_coverage_ratio<=0||opt.ground.min_coverage_ratio>1||opt.ground.cluster_tolerance<=0||opt.ground.max_rms<=0||opt.ground.max_step<0||opt.ground.support_radius<0||opt.ground.min_normal_z<=0||opt.ground.min_normal_z>1||opt.ground.low_percentile<=0||opt.ground.low_percentile>100||opt.ground.min_inliers<3)
      throw std::runtime_error("地图分辨率、体素或地面参数超出有效范围");
    if(opt.ground.classification_threshold>opt.ground.inlier_threshold)
      throw std::runtime_error("地面点分类容差不得大于拟合容差");
    if(opt.processing_threads<0||opt.processing_threads>64||opt.post_noise_radius<=0||
       opt.post_noise_min_neighbors<1||opt.post_noise_min_neighbors>10000000)
      throw std::runtime_error("计算线程数或分离后去噪参数超出有效范围");
    if(opt.ground_backend!="local"&&opt.ground_backend!="grid_map"&&opt.ground_backend!="csf")
      throw std::runtime_error("地面后端必须为 local、grid_map 或 csf");
    if(opt.grid_cluster_tolerance<=0||opt.grid_cluster_tolerance>100||opt.grid_min_cluster_points<1||opt.grid_min_cluster_points>1000000||
       opt.csf_resolution<=0||opt.csf_resolution>100||opt.csf_threshold<=0||opt.csf_threshold>100||
       opt.csf_rigidness<1||opt.csf_rigidness>3||opt.csf_iterations<1||opt.csf_iterations>100000)
      throw std::runtime_error("开源地面后端参数超出有效范围");
    if(opt.vehicle.length<=0||opt.vehicle.width<=0||opt.vehicle.height<=0||opt.vehicle.headroom<0||opt.vehicle.safety_margin<0||opt.vehicle.wheelbase<=0||opt.vehicle.min_turn_radius<=0)
      throw std::runtime_error("车辆尺寸必须为正数，安全余量不得为负");
    if(planner.time_limit_s<=0||planner.step_size<=0||planner.goal_tolerance<=0||planner.snap_distance<0||planner.heading_bins<8||(planner.planner!="grid"&&planner.planner!="hybrid"))
      throw std::runtime_error("规划参数无效");
    if(pcd.empty()) {
      if(!name.empty())pcd=(fs::u8path(maps)/fs::u8path(name)).u8string();
      else {std::vector<fs::path> files;for(const auto& f:fs::directory_iterator(fs::u8path(maps)))if(f.path().extension()==".pcd")files.push_back(f.path());std::sort(files.begin(),files.end());if(files.empty())throw std::runtime_error("地图目录中没有 PCD 文件");pcd=files.front().u8string();}
    }
    if(embedded && out.empty())throw std::runtime_error("内嵌视图需要 --export-dir");
    if(embedded)debug=false;
    if(native_output && (opt.ground_backend=="local" || !roi.empty() || auto_goals || has_start || has_goal || !via.empty() || has_inspect))
      throw std::runtime_error("原生输出仅支持 grid_map 或 csf 的完整PCD，不接受ROI裁切、车辆检查或规划");
  return request;
}
} // namespace pcdnav
