#pragma once

#include "cloud_geometry.hpp"
#include "pcdnav/model/ground.hpp"
#include "pcdnav/model/options.hpp"
#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace pcdnav::algorithm_detail {

using PatchIndex = std::unordered_map<BucketKey, std::size_t>;
PatchIndex makePatchIndex(const std::vector<LocalPlane>& patches,
                          const Bounds& bounds, double voxel_xy);
bool planesMeetAtSharedBoundary(const LocalPlane& patch,
                                const LocalPlane& neighbour, int dx, int dy,
                                double max_step);
bool mapPlanesMeetAtSharedBoundary(const LocalPlane& patch,
                                   const LocalPlane& neighbour, int dx, int dy,
                                   double max_step);
std::vector<std::uint8_t> usableAnchorPatches(
    const std::vector<LocalPlane>& patches, const PatchIndex& patch_index,
    const Bounds& bounds, const GroundOptions& options,
    bool use_local_boundary = false);
bool hasContinuousAnchor(const LocalPlane& patch, const PatchIndex& patch_index,
                         const std::vector<LocalPlane>& patches,
                         const std::vector<std::uint8_t>& usable_anchor,
                         const Bounds& bounds, const GroundOptions& options);
double planeNormalDot(const Plane& first, const Plane& second);

} // namespace pcdnav::algorithm_detail
