#include "pcdnav/algorithms/costmap.hpp"
#include "pcdnav/algorithms/planning.hpp"
#include "pcdnav/backends/ground.hpp"

#include <iostream>
#include <stdexcept>

namespace {
using namespace pcdnav;
void require(bool value,const char* message) {
  if (!value) throw std::runtime_error(message);
}
void add(const CloudPtr& cloud,double x,double y,double z) {
  cloud->push_back(PointT(static_cast<float>(x),static_cast<float>(y),static_cast<float>(z)));
}
double height(double x,double y) { return .1*x+.05*y; }
int cell(const Costmap& map,double x,double y) {
  int row=0,col=0;map.worldToCell(x,y,row,col);return map.index(row,col);
}

void checkAdapter() {
  PipelineOptions options;
  options.resolution=.5;options.ground.support_radius=.1;
  options.enable_ground_completion=false;
  GroundResult ground;
  ground.backend_id="csf";
  ground.terrain=std::make_shared<TerrainRaster>();
  auto& terrain=*ground.terrain;
  terrain.rows=10;terrain.cols=10;terrain.resolution=.5;
  terrain.origin_x=-.5;terrain.origin_y=-.5;
  terrain.height.resize(100);terrain.observed.assign(100,0);
  for(int row=0;row<10;++row) for(int col=0;col<10;++col) {
    terrain.height[row*10+col]=height(-.5+(col+.5)*.5,-.5+(row+.5)*.5);
  }
  CloudPtr cloud(new CloudT);
  // 两个实体点固定完整输入范围，模型边界的有限值不代表自由空间。
  for(double v : {0.,4.}) { add(cloud,v,v,4.);add(ground.obstacles,v,v,4.); }
  for(int row=1;row<=8;++row) for(int col=1;col<=8;++col) {
    if(row==4 && col==4) continue;
    const double x=-.5+(col+.5)*.5,y=-.5+(row+.5)*.5;
    add(cloud,x,y,height(x,y));add(ground.ground,x,y,height(x,y));
    terrain.observed[row*10+col]=1;
  }
  // 同一位置的低障、车体障碍和高空实体必须全部保留。
  for(double offset : {.15,.7,3.}) {
    add(cloud,3.25,3.25,height(3.25,3.25)+offset);
    add(ground.obstacles,3.25,3.25,height(3.25,3.25)+offset);
  }
  const auto map=CostmapAdapter::convert(cloud,ground,options);
  const int slope=cell(map,1.25,1.25),hole=cell(map,1.75,1.75),obstacle=cell(map,3.25,3.25);
  require(std::fabs(map.ground_z[slope]-height(1.25,1.25))<1e-6,"外部坡面高程被改变");
  require(map.ground_patch[slope]==-1 && map.ground_model_cell[slope]==slope &&
          map.ground_evidence[slope]==1,"外部模型来源记录错误");
  require((map.layer_mask[obstacle]&14)==14 && map.lethal[obstacle],"同格多高度实体被覆盖");
  require(std::fabs(map.ceiling_z[obstacle]-height(3.25,3.25)-.15)<1e-6 &&
          std::fabs(map.non_low_ceiling_z[obstacle]-height(3.25,3.25)-.7)<1e-6,
          "排除低障后的净空必须保留同格车体实体，不能跳到高空层");
  require(std::isnan(map.non_low_ceiling_z[hole]),"未观测地面的低障通行净空必须保持未知");
  require(map.region[hole]==5 && std::isnan(map.ground_z[hole]),"模拟面擅自填充未观测空格");
  require(map.region[0]==5 && std::isnan(map.ground_z[0]),"模型边界擅自变成可行地面");

  options.enable_ground_completion=true;
  const auto completed=CostmapAdapter::convert(cloud,ground,options);
  require(completed.ground_completions.size()==1 && completed.ground_completions[0].index==hole,
          "外部模型的封闭小孔未按公共规则审核");
  require(std::fabs(completed.ground_z[hole]-height(1.75,1.75))<1e-6 &&
          completed.ground_evidence[hole]==3 && completed.ground_patch[hole]==-1 &&
          completed.ground_model_cell[hole]==-1,"小孔坡度或推断来源错误");
  require(completed.region[0]==5 && completed.lethal[obstacle],"补全放行了边缘缺测或实体");
  require(completed.non_low_ceiling_z[hole]==completed.ceiling_z[hole],
          "补全后的条件通行净空必须沿用审核通过的净空来源");

  GroundResult no_observation=ground;
  no_observation.ground=CloudPtr(new CloudT);
  const auto unknown=CostmapAdapter::convert(cloud,no_observation,options);
  require(std::isnan(unknown.ground_z[slope]) && unknown.lethal[slope],"仅有模型没有地面点也放行了空间");
  require(unknown.occupied[obstacle] && (unknown.layer_mask[obstacle]&128),"无地面参考的实体被丢弃");

  options.enable_ground_completion=false;options.ground.support_radius=.6;
  const auto before_model=CostmapAdapter::convert(cloud,ground,options);
  terrain.height[10]=terrain.height[11]+.19; // 有限但没有观测的邻格不能改变道路斜率。
  const auto after_model=CostmapAdapter::convert(cloud,ground,options);
  for(std::size_t i=0;i<before_model.ground_z.size();++i) {
    require((std::isnan(before_model.ground_z[i]) && std::isnan(after_model.ground_z[i])) ||
            before_model.ground_z[i]==after_model.ground_z[i],"无观测模型参与了道路坡度计算");
  }
  require(before_model.lethal==after_model.lethal,"无观测模型改变了可通行判断");
  // 格内点偏在角落，邻格点反而离格心更近；来源必须标为邻域模型。
  for(auto& point : ground.ground->points) {
    if(point.x==.75f && point.y==.75f) {point.x=.501f;point.y=.501f;}
    else if(point.x==.25f && point.y==.75f) point.x=.49f;
    point.z=static_cast<float>(height(point.x,point.y));
  }
  const auto off_center=CostmapAdapter::convert(cloud,ground,options);
  const int target=cell(off_center,.75,.75),source=cell(off_center,.25,.75);
  require(off_center.ground_model_cell[target]==source && off_center.ground_evidence[target]==2,
          "邻格模型被误记为同格观测模型");
  terrain.origin_x+=.1;
  bool rejected=false;
  try { CostmapAdapter::convert(cloud,ground,options); }
  catch(const std::invalid_argument&) { rejected=true; }
  require(rejected,"坐标不一致的外部模型未被拒绝");
}

void setBoundaryOptions(PipelineOptions& options) {
  options.resolution=.5;
  options.ground.voxel_xy=1.0;
  options.ground.support_radius=.5;
  options.enable_ground_normalization=false;
  options.enable_ground_ghost_removal=false;
  options.enable_ground_completion=false;
}

void addBoundaryGround(const CloudPtr& cloud,GroundResult& ground) {
  for(double x : {2.1,2.5,2.9}) for(double y : {3.1,3.5,3.9}) {
    const double z=height(x,y);
    add(cloud,x,y,z);add(ground.ground,x,y,z);
  }
}

void checkRejectedPointsDoNotExpandLocalBounds() {
  PipelineOptions options;setBoundaryOptions(options);
  GroundResult ground;ground.backend_id="local";
  LocalPlane patch;patch.x=2.0;patch.y=3.0;patch.size=1.0;
  patch.plane.a=.1;patch.plane.b=.05;patch.plane.valid=true;
  ground.patches.push_back(patch);
  CloudPtr cloud(new CloudT);
  addBoundaryGround(cloud,ground);
  const std::vector<std::pair<double,double>> rejected_xy={
      {-10.,-20.},{40.,50.}};
  for(const auto& xy : rejected_xy) {
    add(cloud,xy.first,xy.second,100.);
    add(ground.obstacles_before_noise,xy.first,xy.second,100.);
    add(ground.post_noise_rejected,xy.first,xy.second,100.);
  }
  const double obstacle_x=3.2,obstacle_y=3.5;
  const double obstacle_z=height(obstacle_x,obstacle_y)+.6;
  add(cloud,obstacle_x,obstacle_y,obstacle_z);
  add(ground.obstacles,obstacle_x,obstacle_y,obstacle_z);
  add(ground.obstacles_before_noise,obstacle_x,obstacle_y,obstacle_z);
  PointT relative(static_cast<float>(obstacle_x),static_cast<float>(obstacle_y),.6f);
  ground.relative->push_back(relative);

  const auto map=CostmapAdapter::convert(cloud,ground,options);
  GroundResult before=ground;before.post_noise_rejected=CloudPtr(new CloudT);
  const auto reference=CostmapAdapter::convert(cloud,before,options);
  const double shift_x=(map.origin_x-reference.origin_x)/options.resolution;
  const double shift_y=(map.origin_y-reference.origin_y)/options.resolution;
  require(std::fabs(shift_x-std::round(shift_x))<1e-6 &&
          std::fabs(shift_y-std::round(shift_y))<1e-6,
          "边界裁切改变了源栅格相位");
  require(map.rows<100 && map.cols<100 && std::fabs(map.origin_x-1.5)<1e-5 &&
          std::fabs(map.origin_y-2.5)<1e-5,
          "局部代价地图仍沿用原始点云的边缘范围");
  const int ground_id=cell(map,2.5,3.5);
  require(std::isfinite(map.ground_z[ground_id]) && map.ground_patch[ground_id]==0,
          "源点云边界变化后局部坡面来源索引错位");

  GroundResult empty_ground;
  CloudPtr rejected_only(new CloudT);
  add(rejected_only,-10.,-20.,100.);add(rejected_only,40.,50.,100.);
  empty_ground.obstacles_before_noise=CloudPtr(new CloudT(*rejected_only));
  empty_ground.post_noise_rejected=CloudPtr(new CloudT(*rejected_only));
  const auto empty=CostmapAdapter::convert(rejected_only,empty_ground,options);
  require(empty.rows==1 && empty.cols==1 && empty.region.size()==1 &&
          empty.region[0]==5 && empty.lethal[0],
          "分类后没有有效点时，已剔除原始点扩成了未知地图");
}

void checkRejectedPointsKeepExternalTerrainCoordinates() {
  PipelineOptions options;setBoundaryOptions(options);
  GroundResult ground;ground.backend_id="csf";
  ground.terrain=std::make_shared<TerrainRaster>();
  auto& terrain=*ground.terrain;
  terrain.rows=101;terrain.cols=101;terrain.resolution=.5;
  terrain.origin_x=-20.5;terrain.origin_y=-40.5;
  terrain.height.resize(static_cast<std::size_t>(terrain.rows)*terrain.cols);
  terrain.observed.assign(terrain.height.size(),1);
  for(int row=0;row<terrain.rows;++row) for(int col=0;col<terrain.cols;++col) {
    const double x=terrain.origin_x+(col+.5)*terrain.resolution;
    const double y=terrain.origin_y+(row+.5)*terrain.resolution;
    terrain.height[static_cast<std::size_t>(row)*terrain.cols+col]=height(x,y);
  }
  CloudPtr cloud(new CloudT);
  addBoundaryGround(cloud,ground);
  for(const auto& point : std::vector<std::pair<double,double>>{{-20.,-40.},{29.5,9.5}}) {
    add(cloud,point.first,point.second,100.);
    add(ground.obstacles_before_noise,point.first,point.second,100.);
    add(ground.post_noise_rejected,point.first,point.second,100.);
  }
  const auto map=CostmapAdapter::convert(cloud,ground,options);
  require(map.rows==4 && map.cols==4 && terrain.rows>map.rows && terrain.cols>map.cols &&
          std::fabs((map.origin_x-terrain.origin_x)/options.resolution-
                    std::round((map.origin_x-terrain.origin_x)/options.resolution))<1e-6 &&
          std::fabs((map.origin_y-terrain.origin_y)/options.resolution-
                    std::round((map.origin_y-terrain.origin_y)/options.resolution))<1e-6,
          "外部地形源格未与缩小后的代价地图分离");
  const int output=cell(map,2.5,3.5);
  const int source_col=static_cast<int>(std::floor((2.5-terrain.origin_x)/terrain.resolution));
  const int source_row=static_cast<int>(std::floor((3.5-terrain.origin_y)/terrain.resolution));
  const int source=source_row*terrain.cols+source_col;
  require(map.ground_model_cell[output]==source && source>=static_cast<int>(map.region.size()) &&
          map.ground_evidence[output]==1,
          "裁小地图后外部模型来源没有按原terrain坐标记录");
  double x=0.,y=0.;map.cellToWorld(output/map.cols,output%map.cols,x,y);
  require(std::fabs(map.ground_z[output]-height(x,y))<1e-5,
          "裁小地图后外部坡面没有沿原terrain坐标采样");
}

void checkCropPreservesPoseAndLayers() {
  PipelineOptions options;options.resolution=.2;options.ground.support_radius=.35;
  options.enable_ground_normalization=false;options.enable_ground_ghost_removal=false;
  options.enable_ground_completion=false;
  GroundResult ground;ground.backend_id="csf";
  ground.terrain=std::make_shared<TerrainRaster>();
  auto& terrain=*ground.terrain;
  const double noise_x=static_cast<float>(-5.11),noise_y=static_cast<float>(-5.08);
  terrain.resolution=options.resolution;
  terrain.origin_x=noise_x-options.resolution;terrain.origin_y=noise_y-options.resolution;
  terrain.cols=static_cast<int>(std::ceil((8.-terrain.origin_x)/options.resolution))+1;
  terrain.rows=static_cast<int>(std::ceil((8.-terrain.origin_y)/options.resolution))+1;
  terrain.height.assign(static_cast<std::size_t>(terrain.rows)*terrain.cols,0.);
  terrain.observed.assign(terrain.height.size(),1);
  CloudPtr cloud(new CloudT);
  for(int x=0;x<=80;++x) for(int y=0;y<=80;++y) {
    add(cloud,x*.1,y*.1,0.);add(ground.ground,x*.1,y*.1,0.);
  }
  add(cloud,4.,4.65,1.);add(ground.obstacles,4.,4.65,1.);
  add(ground.relative,4.,4.65,1.);
  add(cloud,noise_x,noise_y,20.);add(ground.post_noise_rejected,noise_x,noise_y,20.);
  GroundResult before=ground;before.post_noise_rejected=CloudPtr(new CloudT);
  const auto original=CostmapAdapter::convert(cloud,before,options);
  const auto cropped=CostmapAdapter::convert(cloud,ground,options);
  require(cropped.rows<original.rows && cropped.cols<original.cols,
          "保持源栅格相位后没有裁去拒点扩展的外圈");
  const PathPoint pose{2.69,3.83,0.,0.};
  require(!isPoseFree(original,options.vehicle,pose) &&
          isPoseFree(cropped,options.vehicle,pose)==isPoseFree(original,options.vehicle,pose),
          "仅裁边就改变了同一实体旁的整车可行判定");
  for(int row=0;row<cropped.rows;++row) for(int col=0;col<cropped.cols;++col) {
    double x=0.,y=0.;cropped.cellToWorld(row,col,x,y);
    double old_x=0.,old_y=0.;original.cellToWorld(row+cropped.source_row_offset,
        col+cropped.source_col_offset,old_x,old_y);
    require(x==old_x && y==old_y,"裁边格心没有保持源网格的精确运算顺序");
    const int source=cell(original,x,y),target=cropped.index(row,col);
    require(cropped.layer_mask[target]==original.layer_mask[source] &&
            cropped.lethal[target]==original.lethal[source] &&
            cropped.ground_model_cell[target]==original.ground_model_cell[source] &&
            cropped.ground_evidence[target]==original.ground_evidence[source],
            "整格裁边改变了保留格的实体层或地面来源");
    require((std::isnan(cropped.ground_z[target]) && std::isnan(original.ground_z[source])) ||
            std::fabs(cropped.ground_z[target]-original.ground_z[source])<1e-9,
            "整格裁边改变了保留格的实测高程");
    require((cropped.ceiling_z[target]==original.ceiling_z[source]) ||
            ((std::isnan(cropped.ceiling_z[target]) && std::isnan(original.ceiling_z[source])) ||
             std::fabs(cropped.ceiling_z[target]-original.ceiling_z[source])<1e-9),
            "整格裁边改变了保留格的顶部净空");
  }
}

struct ReferenceScene {
  CloudPtr source{new CloudT};
  GroundResult ground;
};

LocalPlane referencePatch(double x,double y,double z) {
  LocalPlane patch;
  patch.x=x;patch.y=y;patch.size=1.05;patch.points=20;patch.inliers=20;
  patch.plane.c=z;patch.plane.valid=true;patch.plane.inlier_ratio=1.0;patch.plane.rms=0.0;
  return patch;
}

ReferenceScene makeReferenceScene(int roads,double target_z,bool body_guard) {
  ReferenceScene scene;
  scene.ground.patches={referencePatch(0,0,0),referencePatch(0,1.05,0),
                        referencePatch(1.05,0,-.5),referencePatch(1.05,1.05,-.5)};
  const auto addGround=[&](float x,float y,float z) {
    add(scene.ground.ground,x,y,z);add(scene.source,x,y,z);
  };
  addGround(0,0,0);
  for(int row=4;row<=6;++row) for(int col=5;col<=7;++col) {
    const float y=static_cast<float>(-.2+(row+.5)*.2);
    const float x=static_cast<float>(-.2+(col+.5)*.2);
    const bool b_cell=row==4&&(col==6||col==7);
    if(roads==2) {
      if(b_cell) addGround(x,y,-.5F);
      continue;
    }
    if(roads==0&&b_cell) {
      addGround(x,y,-.5F);
      continue;
    }
    addGround(col==5?.9F:1.02F,y,0.0F);
  }
  addGround(2.5F,2.5F,0);
  add(scene.ground.obstacles,1.06,.82,target_z);
  add(scene.source,1.06,.82,target_z);
  scene.ground.relative->push_back(PointT(1.06F,.82F,static_cast<float>(target_z+.5)));
  if(body_guard) {
    add(scene.ground.obstacles,1.04,.82,.50);
    add(scene.source,1.04,.82,.50);
    scene.ground.relative->push_back(PointT(1.04F,.82F,.50F));
  }
  return scene;
}

Costmap convertReferenceScene(int roads,double target_z,bool normalization,bool ghost,
                              bool body_guard=false,bool terrain_limits=false) {
  ReferenceScene scene=makeReferenceScene(roads,target_z,body_guard);
  PipelineOptions options;
  options.resolution=.2;options.obstacle_ground_radius=.5;options.min_points_per_cell=1;
  options.ground.voxel_xy=1.05;options.ground.classification_threshold=.06;
  options.ground.inlier_threshold=.12;options.ground.max_step=.20;
  options.ground.support_radius=.35;options.enable_ground_completion=false;
  options.enable_terrain_limits=terrain_limits;options.enable_inflation=false;
  options.enable_ground_normalization=normalization;
  options.enable_ground_ghost_removal=ghost;
  options.normalize_min_neighbors=5;options.ghost_min_neighbors=4;
  options.ghost_mean_neighbors=5;
  return CostmapAdapter::convert(scene.source,scene.ground,options);
}

bool containsPoint(const CloudPtr& cloud,double x,double y,double z) {
  for(const auto& point:cloud->points) {
    if(std::fabs(point.x-x)<1e-5 && std::fabs(point.y-y)<1e-5 &&
       std::fabs(point.z-z)<1e-5) return true;
  }
  return false;
}

void checkAmbiguousRoadReferencesStayPending() {
  for(double target_z : {-.04,-.08}) {
    for(const auto& mode : std::vector<std::pair<bool,bool>>{{false,false},{true,false},
                                                              {false,true},{true,true}}) {
      const Costmap map=convertReferenceScene(0,target_z,mode.first,mode.second);
      const int id=cell(map,1.06,.82);
      require(map.unclassified[id]!=0 && map.occupied[id]!=0 && map.lethal[id]!=0 &&
                  (map.layer_mask[id]&128)!=0 && (map.layer_mask[id]&32)==0 &&
                  map.region[id]==7 && map.unclassified_points->size()==1 &&
                  containsPoint(map.unclassified_points,1.06,.82,target_z) &&
                  map.normalized_ground_points->empty() && map.removed_ghost_points->empty(),
              "双道路参考歧义没有在所有审核开关组合下保留为致命待定实体");
    }
  }

  const Costmap a_residual=convertReferenceScene(1,-.04,true,true);
  const int a_residual_id=cell(a_residual,1.06,.82);
  require(a_residual.unclassified_points->empty() && a_residual.normalized_ground_points->empty() &&
              a_residual.removed_ghost_points->empty() && a_residual.region[a_residual_id]==0 &&
              a_residual.lethal[a_residual_id]==0,
          "仅A道路支持时的浅负残差没有按真实局部面识别");

  const Costmap a_near_ground=convertReferenceScene(1,-.08,true,true);
  const int a_near_ground_id=cell(a_near_ground,1.06,.82);
  require(a_near_ground.normalized_ground_points->size()==1 &&
              containsPoint(a_near_ground.normalized_ground_points,1.06,.82,-.08) &&
              a_near_ground.unclassified_points->empty() &&
              a_near_ground.removed_ghost_points->empty() &&
              a_near_ground.region[a_near_ground_id]==0 && !a_near_ground.lethal[a_near_ground_id],
          "仅A道路支持时的合法近地归一被双道路保护误伤");

  for(double target_z : {-.04,-.08}) {
    const Costmap b_body=convertReferenceScene(2,target_z,true,true);
    const int id=cell(b_body,1.06,.82);
    require((b_body.layer_mask[id]&2)!=0 && b_body.lethal[id]!=0 &&
                b_body.body_points->size()==1 && b_body.unclassified_points->empty() &&
                b_body.normalized_ground_points->empty() && b_body.removed_ghost_points->empty(),
            "仅B道路支持时的车体高度实体没有保留为障碍");
  }

  const Costmap body_guard=convertReferenceScene(0,-.04,true,true,true);
  const int body_id=cell(body_guard,1.06,.82);
  require(body_guard.unclassified[body_id]!=0 && body_guard.lethal[body_id]!=0 &&
              (body_guard.layer_mask[body_id]&2)!=0 && (body_guard.layer_mask[body_id]&128)!=0 &&
              body_guard.unclassified_points->size()==1 &&
              body_guard.normalized_ground_points->empty() && body_guard.removed_ghost_points->empty(),
          "同格车体实体未阻止歧义近地观测被移除");

  const Costmap terrain_guard=convertReferenceScene(0,-.04,true,true,false,true);
  const int terrain_id=cell(terrain_guard,1.06,.82);
  require(terrain_guard.unclassified[terrain_id]!=0 && terrain_guard.lethal[terrain_id]!=0 &&
              (terrain_guard.layer_mask[terrain_id]&64)!=0 &&
              (terrain_guard.layer_mask[terrain_id]&128)!=0 &&
              terrain_guard.normalized_ground_points->empty() &&
              terrain_guard.removed_ghost_points->empty(),
          "地形超限门禁未保护双道路歧义待定实体");
}

void checkNativeBackends() {
  const auto slope=[](double x,double y) {return 2.+.24*(x-11.03)+.06*(y+2.07);};
  CloudPtr cloud(new CloudT);
  for(int ix=0;ix<=80;++ix) for(int iy=0;iy<=60;++iy) {
    const double x=11.03+ix*.1,y=-2.07+iy*.1;
    add(cloud,x,y,slope(x,y));
  }
  for(int iy=0;iy<=60;++iy) for(int iz=1;iz<=30;++iz) {
    const double x=15.03,y=-2.07+iy*.1;
    add(cloud,x,y,slope(x,y)+iz*.08);
  }
  for(double dz : {.2,1.,3.}) add(cloud,17.03,2.93,slope(17.03,2.93)+dz);
  for(const std::string backend : {"grid_map","csf"}) {
    PipelineOptions options;options.ground_backend=backend;
    // 此用例用每层单点验证原始多高度分类，显式关闭新增去噪；滤波保留规则由noise测试覆盖。
    options.enable_post_noise_filter=false;
    options.grid_min_cluster_points=3;
    const auto ground=extractGround(cloud,options);
    require(ground.backend_id==backend && ground.backend_revision.size()==40,"未使用可追溯开源后端");
    require(ground.patches.empty() && ground.terrain && !ground.model_points->empty(),"外部模型缺失或伪造本地平面");
    require(ground.ground->size()>100 && ground.ground->size()+ground.obstacles->size()==cloud->size(),"开源地面分割丢点或未识别坡面");
    const auto map=CostmapAdapter::convert(cloud,ground,options);
    const double z=map.groundAt(12.03,-1.07);
    require(std::isfinite(z) && std::fabs(z-slope(12.03,-1.07))<.16,"开源坡面高程错误（坐标/单位/采样）");
    require((map.layer_mask[cell(map,17.03f,2.93f)]&14)==14,"开源后端丢失同格低障/车体/高空层");
    require((map.layer_mask[cell(map,15.03f,.93f)]&2)!=0,"竖墙被开源高程模型误作为自由地面");
    std::size_t finite_relative=0;
    for(const auto& point : ground.relative->points) if(std::isfinite(point.z)) ++finite_relative;
    require(finite_relative>100,"非地面相对高度阶段没有有效数据");
    std::cout<<backend<<" 原生坡面/墙体/多高度验证通过\n";
  }
  PipelineOptions tiny; tiny.ground_backend="csf";tiny.csf_resolution=1e-300;
  bool rejected=false;
  try {extractGround(cloud,tiny);} catch(const std::runtime_error&) {rejected=true;}
  require(rejected,"极小CSF分辨率未在分配或整数转换前安全拒绝");
  tiny.resolution=1e-300;
  for(const std::string backend : {"local","grid_map","csf"}) {
    tiny.ground_backend=backend;rejected=false;
    try {
      if(backend=="local") CostmapAdapter::convert(cloud,GroundResult{},tiny);
      else extractGround(cloud,tiny);
    } catch(const std::runtime_error&) {rejected=true;}
    require(rejected,"极小代价图分辨率未在整数转换前安全拒绝");
  }
}
}

int main() {
  try {
    checkAdapter();
    checkRejectedPointsDoNotExpandLocalBounds();
    checkRejectedPointsKeepExternalTerrainCoordinates();
    checkCropPreservesPoseAndLayers();
    checkAmbiguousRoadReferencesStayPending();
    checkNativeBackends();
    std::cout<<"统一代价地图转换验证通过\n";return 0;
  }
  catch(const std::exception& error) { std::cerr<<error.what()<<'\n';return 1; }
}
