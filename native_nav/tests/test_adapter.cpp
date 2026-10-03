#include "pcdnav/core.hpp"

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
  try { checkAdapter();checkNativeBackends();std::cout<<"统一代价地图转换验证通过\n";return 0; }
  catch(const std::exception& error) { std::cerr<<error.what()<<'\n';return 1; }
}
