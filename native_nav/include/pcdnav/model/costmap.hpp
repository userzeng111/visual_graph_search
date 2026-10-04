#pragma once

#include "pcdnav/model/point_cloud.hpp"
#include "pcdnav/model/pipeline.hpp"
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

namespace pcdnav {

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
struct Costmap {
  std::vector<PipelineStageRecord> refinement_stages;
  int rows=0,cols=0;
  double origin_x=0,origin_y=0,resolution=.2;
  // 裁边保留源网格运算顺序，避免重新相减的浮点误差把边界点分到相邻格。
  bool source_grid=false;
  double source_origin_x=0,source_origin_y=0;
  int source_col_offset=0,source_row_offset=0;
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
    c=static_cast<int>(std::floor((x-(source_grid?source_origin_x:origin_x))/resolution)-(source_grid?source_col_offset:0));
    r=static_cast<int>(std::floor((y-(source_grid?source_origin_y:origin_y))/resolution)-(source_grid?source_row_offset:0));
  }
  double gridX(double col) const {
    return source_grid?source_origin_x+(col+source_col_offset)*resolution:origin_x+col*resolution;
  }
  double gridY(double row) const {
    return source_grid?source_origin_y+(row+source_row_offset)*resolution:origin_y+row*resolution;
  }
  void cellToWorld(int r,int c,double& x,double& y) const {
    x=gridX(c+.5);y=gridY(r+.5);
  }
  double groundAt(double x,double y) const {
    int r,c;worldToCell(x,y,r,c);
    return inBounds(r,c)?ground_z[index(r,c)]:missingHeight;
  }
};

} // namespace pcdnav
