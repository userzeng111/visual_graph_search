#include "pcdnav/core.hpp"
#include "pcdnav/parallel.hpp"
#include "pcdnav/native_output.hpp"
#include <pcl/io/pcd_io.h>
#include <chrono>
#include <filesystem>
#include <iostream>
#include <initializer_list>
#include <sstream>
#include <stdexcept>

using namespace pcdnav;
namespace fs=std::filesystem;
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
static void emitPipelineStage(const PipelineStageRecord& record) {
  std::cout<<"@@PIPELINE_STAGE {\"stage\":\""<<record.stage
    <<"\",\"elapsed_ms\":"<<record.elapsed_ms
    <<",\"skipped\":"<<(record.skipped?"true":"false")
    <<",\"input_count\":"<<record.input_count
    <<",\"input_kind\":\""<<record.input_kind
    <<"\",\"output_count\":"<<record.output_count
    <<",\"output_kind\":\""<<record.output_kind<<"\"";
  for(const auto& metric:record.metrics) std::cout<<",\""<<metric.first<<"\":"<<metric.second;
  std::cout<<"}\n";
}
static PipelineStageRecord pipelineStage(const std::string& stage,std::int64_t elapsed_ms,
    bool skipped,std::size_t input_count,const std::string& input_kind,
    std::size_t output_count,const std::string& output_kind,
    std::initializer_list<std::pair<std::string,std::size_t>> metrics={}) {
  PipelineStageRecord record;
  record.stage=stage;record.elapsed_ms=elapsed_ms;record.skipped=skipped;
  record.input_count=input_count;record.input_kind=input_kind;
  record.output_count=output_count;record.output_kind=output_kind;
  record.metrics.assign(metrics.begin(),metrics.end());
  return record;
}
static void usage() {
  std::cout<<"离线点云代价地图与车辆规划（C++/PCL/VTK）\n"
    <<"pcdnav_cli --pcd 地图.pcd [--export-dir 目录] [--mode full|debug]\n"
    <<"  默认仅建图；--start x,y[,yaw] --goal x,y[,yaw] 或 --auto-goals 执行规划\n"
    <<"  --via x,y 可重复；--planner hybrid|grid；--allow-reverse；--no-smooth\n"
    <<"  --resolution 0.2 --voxel 0（默认关闭） --noise-radius 0.35 --noise-min-neighbors 3\n"
    <<"  --no-noise 关闭半径离群点滤波；--no-local-surface-growth 保留严格粗平面种子\n"
    <<"  --threads 0 自动最多8线程，1串行；--no-post-noise 关闭分离后非地面去噪\n"
    <<"  --post-noise-radius 0.35 --post-noise-min-neighbors 3（不计自身及地面）\n"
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
int main(int argc,char** argv) {
  std::cout << std::unitbuf;
  try {
    PipelineOptions opt;PlannerOptions planner;
    std::string pcd,maps="PCD/maps",name,out,shots,png;
    bool debug=false,embedded=false,auto_goals=false,cost_only=false,has_start=false,has_goal=false,has_inspect=false,native_output=false;
    PathPoint start,goal,inspect;std::vector<PathPoint> via;
    std::vector<double> roi;
    for(int i=1;i<argc;++i) {
      std::string a=argv[i];auto next=[&](){if(++i>=argc)throw std::runtime_error("缺少参数值："+a);return std::string(argv[i]);};
      auto num=[&](){return numeric(next(),a);};
      auto integer=[&](int minimum=1){double v=num();if(v<minimum||v>10000000||std::floor(v)!=v)throw std::runtime_error(a+(minimum==0?" 必须是非负整数":" 必须是正整数"));return static_cast<int>(v);};
      if(a=="--help"||a=="-h"){usage();return 0;}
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
    auto t0=std::chrono::steady_clock::now();
    if(!shots.empty())fs::create_directories(fs::u8path(shots));
    auto stage=[&](const VtkScene& scene,const std::string& title,const std::string& file){
      if(debug||!shots.empty())showVtk(scene,title+" — "+fs::u8path(pcd).filename().u8string(),shots.empty()?"":(fs::u8path(shots)/file).u8string(),debug);
    };
    DebugStages stages;
    if(native_output) {
      stages.raw=CloudPtr(new CloudT);
      if(pcl::io::loadPCDFile<PointT>(pcd,*stages.raw)<0 || stages.raw->empty())
        throw std::runtime_error("无法读取原始PCD或点云为空："+pcd);
    } else {
      const auto load_started=std::chrono::steady_clock::now();
      stages.raw=loadPcd(pcd);
      const auto load_ms=std::chrono::duration_cast<std::chrono::milliseconds>(
          std::chrono::steady_clock::now()-load_started).count();
      emitPipelineStage(pipelineStage("load",load_ms,false,0,"none",
                                      stages.raw->size(),"points"));
    }
    if(native_output) {
      std::cout<<"[原生] 原始点云 "<<stages.raw->size()<<"；采用固定上游默认参数，不执行项目预处理或代价地图转换\n";
      const auto result=buildNativeOutput(stages.raw,opt.ground_backend);
      if(!out.empty()) {exportNativeOutput(result,out);std::cout<<"原生结果保存在 "<<out<<"\n";}
      VtkScene native_scene;native_scene.cloud=result.raw;
      stage(native_scene,"原生输入：完整PCD","01_raw.png");
      native_scene={};native_scene.cloud=result.model;
      stage(native_scene,"原生模型："+result.backend_id,"02_native_model.png");
      native_scene.top_view=true;
      stage(native_scene,"原生模型俯视："+result.backend_id,"03_native_top.png");
      if(result.backend_id=="csf") {
        native_scene={};native_scene.highlight=result.ground;native_scene.rejected=result.obstacles;
        stage(native_scene,"CSF 原生分类：绿=地面，红=非地面","04_native_segmentation.png");
      }
      if(!png.empty())showVtk(native_scene,"开源原生输出",png,false);
      std::cout<<"原生构建耗时 "<<std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now()-t0).count()<<" ms\n";
      if(embedded) {
        std::cout<<"@@NATIVE_READY\n@@VTK_READY\n";
        showEmbeddedNativeVtk(result,fs::u8path(pcd).filename().u8string(),(fs::u8path(out)/"vtk_frame.png").u8string());
      }
      return 0;
    }
    std::cout<<"计算线程上限 "<<processingThreadCount(opt.processing_threads)<<"（配置 "<<opt.processing_threads<<"；CSF布料约束串行）\n";
    stages=preparePointCloud(stages.raw,opt,roi,emitPipelineStage);
    std::cout<<"[1] 原始点云 "<<stages.raw->size()<<"\n";VtkScene scene;scene.cloud=stages.raw;stage(scene,"1 原始离线地图","01_raw.png");
    std::cout<<"[2] "<<(opt.voxel_size>0?"体素降采样":"未降采样（保留原始点）")<<" "<<stages.voxel->size()<<"\n";scene.cloud=stages.voxel;stage(scene,"2 体素降采样","02_voxel.png");
    std::cout<<"[2.1] "<<(opt.enable_noise_filter?"孤立点去噪":"已关闭孤立点去噪")
             <<" 保留 "<<stages.filtered->size()<<" 剔除 "<<stages.rejected->size()<<"\n";
    scene={};scene.cloud=stages.filtered;scene.rejected=stages.rejected;stage(scene,"2.1 孤立点去噪","02_filtered.png");
    auto ground=extractGround(stages.filtered,opt);
    stages.candidates=ground.candidates;stages.ground=ground.ground;stages.obstacles=ground.obstacles;stages.relative=ground.relative;
    stages.obstacles_before_noise=ground.obstacles_before_noise;stages.post_noise_rejected=ground.post_noise_rejected;
    int valid=0,recovered=0;size_t local_surface_cells=0;
    for(const auto& p:ground.patches){
      valid+=p.plane.valid;recovered+=p.plane.valid&&p.recovered;
      local_surface_cells+=static_cast<size_t>(std::count_if(p.local_surfaces.begin(),p.local_surfaces.end(),[](const LocalSurface& surface){return surface.plane.valid;}));
    }
    size_t model_cells=0,observed_model_cells=0;
    if(ground.terrain) {
      model_cells=ground.terrain->height.size();
      observed_model_cells=static_cast<size_t>(std::count(ground.terrain->observed.begin(),ground.terrain->observed.end(),uint8_t{1}));
    }
    emitPipelineStage(pipelineStage("ground",ground.separation_ms,false,stages.filtered->size(),"points",
        ground.ground->size()+ground.obstacles_before_noise->size(),"points",
        {{"ground_points",ground.ground->size()},
         {"non_ground_points",ground.obstacles_before_noise->size()},
         {"model_points",ground.model_points->size()},
         {"valid_patches",static_cast<std::size_t>(valid)},
         {"local_surface_cells",local_surface_cells},
         {"surface_growth_enabled",opt.ground.enable_surface_growth?1U:0U}}));
    emitPipelineStage(pipelineStage("post_noise",ground.post_noise_ms,!opt.enable_post_noise_filter,
        ground.obstacles_before_noise->size(),"points",ground.obstacles->size(),"points",
        {{"rejected_points",ground.post_noise_rejected->size()}}));
    std::cout<<"[3.1] 分离后非地面去噪"<<(opt.enable_post_noise_filter?"":"（已关闭）")
             <<" 输入 "<<ground.obstacles_before_noise->size()<<" 保留 "<<ground.obstacles->size()
             <<" 剔除 "<<ground.post_noise_rejected->size()<<"，地面保持 "<<ground.ground->size()<<" 点\n";
    std::cout<<"[3] 地面后端 "<<ground.backend_label<<"（"<<ground.backend_id;
    if(!ground.backend_revision.empty())std::cout<<" @ "<<ground.backend_revision;
    std::cout<<"）地面点 "<<ground.ground->size()<<" 非地面点 "<<ground.obstacles->size()
             <<" 模型点 "<<ground.model_points->size()<<" 模型格 "<<model_cells<<"（实测支撑 "<<observed_model_cells<<"）";
    if(ground.backend_id=="local") {
      std::cout<<"；局部平面 "<<valid<<"/"<<ground.patches.size()<<"（低分位恢复 "<<recovered;
      if(opt.ground.enable_surface_growth)std::cout<<"，区域生长局部面 "<<local_surface_cells;
      else std::cout<<"，局部面生长已关闭";
      std::cout<<"）";
    }
    std::cout<<"\n";
    scene={};
    if(ground.backend_id=="local") {
      scene.cloud=stages.candidates;scene.patches=&ground.patches;
      stage(scene,"3 局部体素与候选平面","03_patches.png");
    } else {
      scene.cloud=ground.model_points;
      stage(scene,"3 "+ground.backend_label+"适配后的地面模型（模型不等于可通行）","03_model.png");
    }
    scene={};scene.highlight=stages.ground;scene.rejected=stages.obstacles_before_noise;scene.patches=&ground.patches;stage(scene,"4 地面与非地面分离（去噪前）","04_segmentation.png");
    scene={};scene.cloud=stages.obstacles;scene.rejected=stages.post_noise_rejected;stage(scene,"4.1 非地面去噪：青蓝保留，红色剔除","04_post_noise.png");
    scene={};scene.cloud=stages.relative;stage(scene,"5 非地面点相对高度（仅此图使用相对 Z）","05_relative.png");
    const auto costmap_started=std::chrono::steady_clock::now();
    auto cm=CostmapAdapter::convert(stages.filtered,ground,opt);
    const auto costmap_ms=std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now()-costmap_started).count();
    const std::size_t free_cells=static_cast<std::size_t>(std::count(cm.region.begin(),cm.region.end(),uint8_t{0}));
    const std::size_t unknown_cells=static_cast<std::size_t>(std::count(cm.region.begin(),cm.region.end(),uint8_t{5}));
    const std::size_t occupied_cells=static_cast<std::size_t>(std::count(cm.occupied.begin(),cm.occupied.end(),uint8_t{1}));
    for(const auto& record:cm.refinement_stages) emitPipelineStage(record);
    emitPipelineStage(pipelineStage("costmap",costmap_ms,false,ground.ground->size()+ground.obstacles->size(),"points",
        cm.region.size(),"cells",{{"free_cells",free_cells},{"unknown_cells",unknown_cells},
        {"occupied_cells",occupied_cells}}));
    const auto recovered_cells=std::count_if(cm.ground_completions.begin(),cm.ground_completions.end(),[](const GroundCompletion& c){return c.kind==1;});
    std::cout<<"[5.1] 地面补全：真实点回收 "<<recovered_cells<<" 格，内部缺口推断 "
             <<cm.ground_completions.size()-static_cast<size_t>(recovered_cells)<<" 格；净空推断单独标记\n";
    scene={};scene.costmap=&cm;scene.ground_completion=true;scene.top_view=true;
    stage(scene,"5.1 地面补全来源验证","05_ground_completion.png");
    scene={};scene.cloud=stages.ground;scene.highlight=cm.normalized_ground_points;scene.rejected=cm.unclassified_points;
    stage(scene,"5.2 近地点归一：亮绿接受，红色仍待定","05_normalized_ground.png");
    scene={};scene.cloud=stages.ground;scene.rejected=cm.removed_ghost_points;
    stage(scene,"5.3 疑似残影：红色为剔除点，地面未改变","05_removed_ghost.png");
    std::vector<size_t> layer_counts(8,0);for(auto mask:cm.layer_mask)for(size_t bit=0;bit<layer_counts.size();++bit)if((mask&(uint8_t{1}<<bit))!=0)++layer_counts[bit];
    size_t legacy_free=0;for(auto r:cm.region)if(r==0)++legacy_free;
    std::cout<<"[6] 代价地图 "<<cm.rows<<"x"<<cm.cols<<" 图层位统计（同一格可共存）：可行 "<<layer_counts[0]<<" 车体障碍 "<<layer_counts[1]<<" 低障 "<<layer_counts[2]<<" 高空 "<<layer_counts[3]<<" 膨胀 "<<layer_counts[4]<<" 未知空间 "<<layer_counts[5]<<" 地形超限 "<<layer_counts[6]<<" 已占据待定 "<<layer_counts[7]<<"；实体占据不等同车辆致命，高空可能不阻挡；旧主类别摘要：可行 "<<legacy_free<<"/"<<cm.region.size()<<"\n";
    PlanResult plan;const bool planning=!cost_only&&(auto_goals||has_start||has_goal||!via.empty());
    bool planning_attempted=false;std::size_t planning_input_count=0;
    std::int64_t planning_ms=0;
    if(planning) {
      bool endpoints_ready=true;
      if(auto_goals||!has_start||!has_goal) {
        PathPoint s,g;
        if(!autoGoals(cm,opt.vehicle,s,g)) {
          endpoints_ready=false;plan.message="没有足够的车辆安全直线段供自动演示选点；代价地图已保留，可手动选点检查";
        } else {if(auto_goals||!has_start)start=s;if(auto_goals||!has_goal)goal=g;}
      }
      if(endpoints_ready) {
        std::vector<PathPoint> points{start};points.insert(points.end(),via.begin(),via.end());points.push_back(goal);
        planning_attempted=true;planning_input_count=points.size();
        const auto planning_started=std::chrono::steady_clock::now();
        plan=planWaypoints(cm,opt.vehicle,points,planner);
        planning_ms=std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now()-planning_started).count();
      }
    }else{plan.success=std::any_of(cm.lethal.begin(),cm.lethal.end(),[](uint8_t v){return v==0;});plan.message=plan.success?"代价地图构建完成，未请求路径规划":"建图结果没有经过验证的可通行地面";}
    emitPipelineStage(pipelineStage("plan",planning_ms,!planning_attempted,
        planning_input_count,"waypoints",plan.path.size(),"path_points",
        {{"success",plan.success?1U:0U}}));
    std::cout<<"[7] "<<plan.message<<" 路径点 "<<plan.path.size()<<"\n";
    std::vector<PathPoint> display=plan.path;
    if(has_inspect){inspect.z=cm.groundAt(inspect.x,inspect.y);if(!std::isfinite(inspect.z))throw std::runtime_error("检查位置没有有效地面");if(!std::isfinite(inspect.yaw))inspect.yaw=0;display={inspect};}
    scene={};scene.costmap=&cm;scene.path=&display;scene.vehicle=&opt.vehicle;stage(scene,"6 局部地面代价地图与固定车高","06_costmap_3d.png");
    scene.top_view=true;stage(scene,"7 代价地图俯视与离线路径","07_costmap_top.png");
    if(!png.empty()) {auto parent=fs::u8path(png).parent_path();if(!parent.empty())fs::create_directories(parent);showVtk(scene,"代价地图俯视",png,false);}
    if(!out.empty()){std::string error;if(!exportForUi(cm,plan,ground,stages,opt,out,error))throw std::runtime_error(error);std::cout<<"导出目录："<<out<<"\n";}
    std::cout<<"总耗时 "<<std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now()-t0).count()<<" ms\n";
    if(embedded) {
      std::cout<<"@@NAV_READY 1\n";
      std::cout<<"@@VTK_READY\n";
      showEmbeddedVtk(stages,ground,cm,display,plan,opt,planner,fs::u8path(pcd).filename().u8string(),(fs::u8path(out)/"vtk_frame.png").u8string());
    }
    return plan.success?0:3;
  }catch(const std::exception& e){std::cerr<<"[错误] "<<e.what()<<"\n";return 2;}
}
