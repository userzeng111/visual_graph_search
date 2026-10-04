#pragma once

#include "pcdnav/model/point_cloud.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace pcdnav::algorithm_detail {

using BucketKey = std::uint64_t;
inline BucketKey bucketKey(int x, int y) {
  return (static_cast<BucketKey>(static_cast<std::uint32_t>(y)) << 32U) |
         static_cast<std::uint32_t>(x);
}

struct Bounds {
  double min_x = 0.0, max_x = 0.0, min_y = 0.0, max_y = 0.0;
  bool valid = false;
};

inline Bounds cloudBounds(const CloudPtr& cloud) {
  Bounds out;
  if (!cloud) return out;
  for (const auto& point : cloud->points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
        !std::isfinite(point.z)) continue;
    if (!out.valid) {
      out.min_x = out.max_x = point.x;
      out.min_y = out.max_y = point.y;
      out.valid = true;
      continue;
    }
    out.min_x = std::min(out.min_x, static_cast<double>(point.x));
    out.max_x = std::max(out.max_x, static_cast<double>(point.x));
    out.min_y = std::min(out.min_y, static_cast<double>(point.y));
    out.max_y = std::max(out.max_y, static_cast<double>(point.y));
  }
  return out;
}

inline CloudPtr makeCloud() { return CloudPtr(new CloudT()); }

} // namespace pcdnav::algorithm_detail
