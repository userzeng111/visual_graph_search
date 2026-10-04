#pragma once

#include "pcdnav/model/point_cloud.hpp"
#include <string>

namespace pcdnav {

CloudPtr loadPcd(const std::string& path);
// 完整保留原生入口的输入顺序和非有限点，交由原生后端记录来源。
CloudPtr loadRawPcd(const std::string& path);

} // namespace pcdnav
