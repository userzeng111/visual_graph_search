#pragma once

#include "pcdnav/model/native_output.hpp"

namespace pcdnav {

// 写入原生schema_version=1结果；失败抛出中文异常。
void exportNativeOutput(const NativeOutput& result, const std::string& directory);

} // namespace pcdnav
