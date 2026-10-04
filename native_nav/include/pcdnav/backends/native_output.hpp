#pragma once

#include "pcdnav/model/native_output.hpp"

namespace pcdnav {

NativeOutput buildNativeOutput(const CloudPtr& raw, const std::string& backend);

} // namespace pcdnav
