#include "pcdnav/controllers/pipeline_controller.hpp"
#include "pcdnav/controllers/point_cloud_pipeline.hpp"
#include "pcdnav/algorithms/costmap.hpp"
#include "pcdnav/algorithms/planning.hpp"
#include "pcdnav/backends/ground.hpp"
#include "pcdnav/backends/native_output.hpp"
#include "pcdnav/io/pcd_io.hpp"
#include "pcdnav/io/native_export.hpp"
#include "pcdnav/io/ui_export.hpp"
#include "pcdnav/io/embedded_protocol.hpp"
#include "pcdnav/parallel.hpp"
#include <algorithm>
#include <chrono>
#include <filesystem>
#include <initializer_list>
#include <ostream>
#include <stdexcept>

namespace pcdnav {
namespace fs=std::filesystem;
namespace {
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
}

int runPipeline(PipelineRequest request,const PipelineViews& views,std::ostream& output) {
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
  const auto emitStage=[&](const PipelineStageRecord& record){io::emitPipelineStage(output,record);};
  const auto show=[&](const VtkScene& scene,const std::string& title,const std::string& screenshot,bool interactive){
    if(!views.show) throw std::runtime_error("当前入口未提供VTK视图");
    views.show(scene,title,screenshot,interactive);
  };
  if(embedded && !(native_output?bool(views.native):bool(views.navigation)))
    throw std::runtime_error("当前入口未提供内嵌VTK会话");
    auto t0=std::chrono::steady_clock::now();
    if(!shots.empty())fs::create_directories(fs::u8path(shots));
    auto stage=[&](const VtkScene& scene,const std::string& title,const std::string& file){
      if(debug||!shots.empty())show(scene,title+" — "+fs::u8path(pcd).filename().u8string(),shots.empty()?"":(fs::u8path(shots)/file).u8string(),debug);
    };
    DebugStages stages;
    if(native_output) {
      stages.raw=loadRawPcd(pcd);
    } else {
      const auto load_started=std::chrono::steady_clock::now();
      stages.raw=loadPcd(pcd);
      const auto load_ms=std::chrono::duration_cast<std::chrono::milliseconds>(
          std::chrono::steady_clock::now()-load_started).count();
      emitStage(pipelineStage("load",load_ms,false,0,"none",
                                      stages.raw->size(),"points"));
    }
    if(native_output) {
      output<<"[原生] 原始点云 "<<stages.raw->size()<<"；采用固定上游默认参数，不执行项目预处理或代价地图转换\n";
      const auto result=buildNativeOutput(stages.raw,opt.ground_backend);
      if(!out.empty()) {exportNativeOutput(result,out);output<<"原生结果保存在 "<<out<<"\n";}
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
      if(!png.empty())show(native_scene,"开源原生输出",png,false);
      output<<"原生构建耗时 "<<std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now()-t0).count()<<" ms\n";
      if(embedded) {
        output<<"@@NATIVE_READY\n@@VTK_READY\n";
        views.native(result,fs::u8path(pcd).filename().u8string(),(fs::u8path(out)/"vtk_frame.png").u8string());
      }
      return 0;
    }
    output<<"计算线程上限 "<<processingThreadCount(opt.processing_threads)<<"（配置 "<<opt.processing_threads;
    if(opt.ground_backend=="csf")output<<"；CSF布料迭代串行";
    output<<"）\n";
    stages=preparePointCloud(stages.raw,opt,roi,emitStage);
    output<<"[1] 原始点云 "<<stages.raw->size()<<"\n";VtkScene scene;scene.cloud=stages.raw;stage(scene,"1 原始离线地图","01_raw.png");
    output<<"[2] "<<(opt.voxel_size>0?"体素降采样":"未降采样（保留原始点）")<<" "<<stages.voxel->size()<<"\n";scene.cloud=stages.voxel;stage(scene,"2 体素降采样","02_voxel.png");
    output<<"[2.1] "<<(opt.enable_noise_filter?"孤立点去噪":"已关闭孤立点去噪")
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
    emitStage(pipelineStage("ground",ground.separation_ms,false,stages.filtered->size(),"points",
        ground.ground->size()+ground.obstacles_before_noise->size(),"points",
        {{"ground_points",ground.ground->size()},
         {"non_ground_points",ground.obstacles_before_noise->size()},
         {"model_points",ground.model_points->size()},
         {"valid_patches",static_cast<std::size_t>(valid)},
         {"local_surface_cells",local_surface_cells},
         {"surface_growth_enabled",opt.ground.enable_surface_growth?1U:0U}}));
    emitStage(pipelineStage("post_noise",ground.post_noise_ms,!opt.enable_post_noise_filter,
        ground.obstacles_before_noise->size(),"points",ground.obstacles->size(),"points",
        {{"rejected_points",ground.post_noise_rejected->size()},
         {"fragment_candidate_attempts",ground.fragment_candidate_attempts},
         {"fragment_rejected_points",ground.fragment_rejected->size()}}));
    output<<"[3.1] 分离后非地面去噪"<<(opt.enable_post_noise_filter?"":"（已关闭）")
             <<" 输入 "<<ground.obstacles_before_noise->size()<<" 保留 "<<ground.obstacles->size()
             <<" 剔除 "<<ground.post_noise_rejected->size()<<"，地面保持 "<<ground.ground->size()<<" 点\n";
    output<<"[3] 地面后端 "<<ground.backend_label<<"（"<<ground.backend_id;
    if(!ground.backend_revision.empty())output<<" @ "<<ground.backend_revision;
    output<<"）地面点 "<<ground.ground->size()<<" 非地面点 "<<ground.obstacles->size()
             <<" 模型点 "<<ground.model_points->size()<<" 模型格 "<<model_cells<<"（实测支撑 "<<observed_model_cells<<"）";
    if(ground.backend_id=="local") {
      output<<"；局部平面 "<<valid<<"/"<<ground.patches.size()<<"（低分位恢复 "<<recovered;
      if(opt.ground.enable_surface_growth)output<<"，区域生长局部面 "<<local_surface_cells;
      else output<<"，局部面生长已关闭";
      output<<"）";
    }
    output<<"\n";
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
    for(const auto& record:cm.refinement_stages) emitStage(record);
    emitStage(pipelineStage("costmap",costmap_ms,false,ground.ground->size()+ground.obstacles->size(),"points",
        cm.region.size(),"cells",{{"free_cells",free_cells},{"unknown_cells",unknown_cells},
        {"occupied_cells",occupied_cells}}));
    const auto recovered_cells=std::count_if(cm.ground_completions.begin(),cm.ground_completions.end(),[](const GroundCompletion& c){return c.kind==1;});
    output<<"[5.1] 地面补全：真实点回收 "<<recovered_cells<<" 格，内部缺口推断 "
             <<cm.ground_completions.size()-static_cast<size_t>(recovered_cells)<<" 格；净空推断单独标记\n";
    scene={};scene.costmap=&cm;scene.ground_completion=true;scene.top_view=true;
    stage(scene,"5.1 地面补全来源验证","05_ground_completion.png");
    scene={};scene.cloud=stages.ground;scene.highlight=cm.normalized_ground_points;scene.rejected=cm.unclassified_points;
    stage(scene,"5.2 近地点归一：亮绿接受，红色仍待定","05_normalized_ground.png");
    scene={};scene.cloud=stages.ground;scene.rejected=cm.removed_ghost_points;
    stage(scene,"5.3 疑似残影：红色为剔除点，地面未改变","05_removed_ghost.png");
    std::vector<size_t> layer_counts(8,0);for(auto mask:cm.layer_mask)for(size_t bit=0;bit<layer_counts.size();++bit)if((mask&(uint8_t{1}<<bit))!=0)++layer_counts[bit];
    size_t legacy_free=0;for(auto r:cm.region)if(r==0)++legacy_free;
    output<<"[6] 代价地图 "<<cm.rows<<"x"<<cm.cols<<" 图层位统计（同一格可共存）：可行 "<<layer_counts[0]<<" 车体障碍 "<<layer_counts[1]<<" 低障 "<<layer_counts[2]<<" 高空 "<<layer_counts[3]<<" 膨胀 "<<layer_counts[4]<<" 未知空间 "<<layer_counts[5]<<" 地形超限 "<<layer_counts[6]<<" 已占据待定 "<<layer_counts[7]<<"；实体占据不等同车辆致命，高空可能不阻挡；旧主类别摘要：可行 "<<legacy_free<<"/"<<cm.region.size()<<"\n";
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
    emitStage(pipelineStage("plan",planning_ms,!planning_attempted,
        planning_input_count,"waypoints",plan.path.size(),"path_points",
        {{"success",plan.success?1U:0U}}));
    output<<"[7] "<<plan.message<<" 路径点 "<<plan.path.size()<<"\n";
    std::vector<PathPoint> display=plan.path;
    if(has_inspect){inspect.z=cm.groundAt(inspect.x,inspect.y);if(!std::isfinite(inspect.z))throw std::runtime_error("检查位置没有有效地面");if(!std::isfinite(inspect.yaw))inspect.yaw=0;display={inspect};}
    scene={};scene.costmap=&cm;scene.path=&display;scene.vehicle=&opt.vehicle;stage(scene,"6 局部地面代价地图与固定车高","06_costmap_3d.png");
    scene.top_view=true;stage(scene,"7 代价地图俯视与离线路径","07_costmap_top.png");
    if(!png.empty()) {auto parent=fs::u8path(png).parent_path();if(!parent.empty())fs::create_directories(parent);show(scene,"代价地图俯视",png,false);}
    if(!out.empty()) {
      const auto export_started=std::chrono::steady_clock::now();
      std::string error;
      if(!exportForUi(cm,plan,ground,stages,opt,out,error))throw std::runtime_error(error);
      const auto export_ms=std::chrono::duration_cast<std::chrono::milliseconds>(
          std::chrono::steady_clock::now()-export_started).count();
      emitStage(pipelineStage("export",export_ms,false,cm.region.size(),"cells",
          cm.region.size(),"cells"));
      output<<"导出目录："<<out<<"\n";
    }
    output<<"总耗时 "<<std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now()-t0).count()<<" ms\n";
    if(embedded) {
      output<<"@@NAV_READY 1\n";
      output<<"@@VTK_READY\n";
      views.navigation(stages,ground,cm,display,plan,opt,planner,fs::u8path(pcd).filename().u8string(),(fs::u8path(out)/"vtk_frame.png").u8string());
    }
    return plan.success?0:3;
}
} // namespace pcdnav
