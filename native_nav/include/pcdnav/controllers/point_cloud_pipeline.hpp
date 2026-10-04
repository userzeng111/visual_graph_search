#pragma once

#include "pcdnav/model/pipeline.hpp"
#include "pcdnav/model/options.hpp"

namespace pcdnav {

DebugStages preparePointCloud(const CloudPtr& input,const PipelineOptions& options,
                              const std::vector<double>& roi={},
                              const PipelineStageCallback& on_stage={});

} // namespace pcdnav
