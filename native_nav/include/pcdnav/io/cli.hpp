#pragma once

#include "pcdnav/model/request.hpp"
#include <iosfwd>

namespace pcdnav {

PipelineRequest parseCommandLine(int argc,char** argv);
void printUsage(std::ostream& output);

} // namespace pcdnav
