#pragma once

#include "pcdnav/model/request.hpp"
#include "pcdnav/model/scene.hpp"
#include "pcdnav/model/native_output.hpp"
#include <functional>
#include <iosfwd>

namespace pcdnav {

// 回调必须同步消费借用场景，模型在本次runPipeline返回前有效。
struct PipelineViews {
  std::function<void(const VtkScene&,const std::string&,const std::string&,bool)> show;
  std::function<void(const DebugStages&,const GroundResult&,const Costmap&,const std::vector<PathPoint>&,const PlanResult&,const PipelineOptions&,const PlannerOptions&,const std::string&,const std::string&)> navigation;
  std::function<void(const NativeOutput&,const std::string&,const std::string&)> native;
};

// 请求按值传入，自动端点和检查位姿的调整不反写其他会话。
int runPipeline(PipelineRequest request,const PipelineViews& views,std::ostream& output);

} // namespace pcdnav
