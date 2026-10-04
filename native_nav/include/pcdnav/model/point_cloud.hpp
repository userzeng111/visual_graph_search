#pragma once

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <limits>

namespace pcdnav {

using PointT=pcl::PointXYZ;
using CloudT=pcl::PointCloud<PointT>;
using CloudPtr=CloudT::Ptr;
constexpr double missingHeight=std::numeric_limits<double>::quiet_NaN();

} // namespace pcdnav
