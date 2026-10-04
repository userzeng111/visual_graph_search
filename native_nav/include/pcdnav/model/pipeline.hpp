#pragma once

#include "pcdnav/model/point_cloud.hpp"
#include <cstdint>
#include <functional>
#include <string>
#include <utility>
#include <vector>

namespace pcdnav {

struct PipelineStageRecord {
  std::string stage;
  std::int64_t elapsed_ms=0;
  bool skipped=false;
  std::size_t input_count=0,output_count=0;
  std::string input_kind="points",output_kind="points";
  std::vector<std::pair<std::string,std::size_t>> metrics;
};
using PipelineStageCallback=std::function<void(const PipelineStageRecord&)>;
struct DebugStages {
  CloudPtr raw,voxel,filtered,rejected,candidates,ground,obstacles,relative;
  CloudPtr obstacles_before_noise,post_noise_rejected;
};

} // namespace pcdnav
