#pragma once

#include "pcdnav/model/ground.hpp"
#include "pcdnav/model/options.hpp"

namespace pcdnav {

GroundResult extractGround(const CloudPtr& cloud,const PipelineOptions& options);

} // namespace pcdnav
