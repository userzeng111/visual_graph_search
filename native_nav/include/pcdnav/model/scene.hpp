#pragma once

#include "pcdnav/model/ground.hpp"
#include "pcdnav/model/costmap.hpp"
#include "pcdnav/model/planning.hpp"

namespace pcdnav {

// 场景只借用数据；调用方保证数据活到同步绘制返回，视图不得保存这些指针。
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

} // namespace pcdnav
