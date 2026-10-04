#pragma once

#include "pcdnav/model/costmap.hpp"
#include "pcdnav/model/ground.hpp"
#include "pcdnav/model/options.hpp"
#include "pcdnav/model/planning.hpp"

namespace pcdnav {

std::string waypointChecksJson(const std::vector<WaypointCheck>& checks);
std::string planResultJson(const PlanResult& plan);
bool exportPlanForUi(const PlanResult& plan,const std::string& directory,std::string& error);
bool exportForUi(const Costmap& cm,const PlanResult& plan,const GroundResult& ground,const DebugStages& stages,const PipelineOptions& options,const std::string& directory,std::string& error);

} // namespace pcdnav
