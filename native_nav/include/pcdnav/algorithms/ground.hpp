#pragma once

#include "pcdnav/model/ground.hpp"
#include "pcdnav/model/options.hpp"

namespace pcdnav {

GroundResult fitLocalGround(const CloudPtr& cloud,const GroundOptions& options,int threads=0);

} // namespace pcdnav
