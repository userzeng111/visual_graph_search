#pragma once

#include "pcdnav/model/costmap.hpp"
#include "pcdnav/model/ground.hpp"
#include "pcdnav/model/options.hpp"

namespace pcdnav {

class CostmapAdapter {
 public:
  static Costmap convert(const CloudPtr& cloud,const GroundResult& ground,const PipelineOptions& options);
};
Costmap buildLocalCostmap(const CloudPtr& cloud,const GroundResult& ground,const PipelineOptions& options);

} // namespace pcdnav
