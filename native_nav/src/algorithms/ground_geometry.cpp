#include "detail/ground_support.hpp"
#include <algorithm>
#include <cmath>
#include <utility>

namespace pcdnav::algorithm_detail {

PatchIndex makePatchIndex(const std::vector<LocalPlane>& patches,
                          const Bounds& bounds, double voxel_xy) {
  PatchIndex index;
  index.reserve(patches.size());
  for (std::size_t i = 0; i < patches.size(); ++i) {
    const auto& patch = patches[i];
    const int bx = static_cast<int>(std::llround((patch.x - bounds.min_x) / voxel_xy));
    const int by = static_cast<int>(std::llround((patch.y - bounds.min_y) / voxel_xy));
    index[bucketKey(bx, by)] = i;
  }
  return index;
}
bool planesMeetAtSharedBoundary(const LocalPlane& patch,
                                const LocalPlane& neighbour, int dx, int dy,
                                double max_step) {
  const double x = dx == 0
                       ? 0.5 * (std::max(patch.x, neighbour.x) +
                                std::min(patch.x + patch.size,
                                         neighbour.x + neighbour.size))
                       : 0.5 * (patch.x + patch.size + neighbour.x);
  const double y = dy == 0
                       ? 0.5 * (std::max(patch.y, neighbour.y) +
                                std::min(patch.y + patch.size,
                                         neighbour.y + neighbour.size))
                       : 0.5 * (patch.y + patch.size + neighbour.y);
  // 锚点与回收验收保持初始粗平面语义；细格局部面只供最终高程和碰撞参考。
  const double patch_height = patch.plane.height(x, y);
  const double neighbour_height = neighbour.plane.height(x, y);
  return std::isfinite(patch_height) && std::isfinite(neighbour_height) &&
         std::fabs(patch_height - neighbour_height) <= max_step;
}
std::vector<std::uint8_t> usableAnchorPatches(
    const std::vector<LocalPlane>& patches, const PatchIndex& patch_index,
    const Bounds& bounds, const GroundOptions& options, bool use_local_boundary) {
  std::vector<std::uint8_t> usable(patches.size(), 0);
  for (std::size_t i = 0; i < patches.size(); ++i) {
    const auto& patch = patches[i];
    if (!patch.plane.valid || patch.recovered) continue;
    const int bx = static_cast<int>(std::llround(
        (patch.x - bounds.min_x) / options.voxel_xy));
    const int by = static_cast<int>(std::llround(
        (patch.y - bounds.min_y) / options.voxel_xy));
    int neighbours = 0;
    int consistent = 0;
    for (const auto& offset : {std::pair<int, int>{-1, 0},
                               std::pair<int, int>{1, 0},
                               std::pair<int, int>{0, -1},
                               std::pair<int, int>{0, 1}}) {
      const auto found = patch_index.find(bucketKey(bx + offset.first, by + offset.second));
      if (found == patch_index.end()) continue;
      const auto& neighbour = patches[found->second];
      if (!neighbour.plane.valid || neighbour.recovered) continue;
      ++neighbours;
      const bool continuous = use_local_boundary
          ? mapPlanesMeetAtSharedBoundary(patch, neighbour, offset.first, offset.second,
                                          options.max_step)
          : planesMeetAtSharedBoundary(patch, neighbour, offset.first, offset.second,
                                       options.max_step);
      if (continuous) {
        ++consistent;
      }
    }
    usable[i] = neighbours < 2 || consistent * 2 >= neighbours;
  }
  return usable;
}
bool hasContinuousAnchor(const LocalPlane& patch, const PatchIndex& patch_index,
                          const std::vector<LocalPlane>& patches,
                          const std::vector<std::uint8_t>& usable_anchor,
                          const Bounds& bounds, const GroundOptions& options) {
  const int bx = static_cast<int>(std::llround(
      (patch.x - bounds.min_x) / options.voxel_xy));
  const int by = static_cast<int>(std::llround(
      (patch.y - bounds.min_y) / options.voxel_xy));
  for (const auto& offset : {std::pair<int, int>{-1, 0},
                             std::pair<int, int>{1, 0},
                             std::pair<int, int>{0, -1},
                             std::pair<int, int>{0, 1}}) {
    const auto found = patch_index.find(bucketKey(bx + offset.first, by + offset.second));
    if (found == patch_index.end() || !usable_anchor[found->second]) continue;
    const auto& anchor = patches[found->second];
    if (!anchor.plane.valid || anchor.recovered) continue;
    if (planesMeetAtSharedBoundary(patch, anchor, offset.first, offset.second,
                                   options.max_step)) {
      return true;
    }
  }
  return false;
}
double planeNormalDot(const Plane& first, const Plane& second) {
  const double first_norm = std::sqrt(1.0 + first.a * first.a + first.b * first.b);
  const double second_norm = std::sqrt(1.0 + second.a * second.a + second.b * second.b);
  return (1.0 + first.a * second.a + first.b * second.b) /
         (first_norm * second_norm);
}
static bool hasLocalSurfaces(const LocalPlane& patch) {
  return std::any_of(patch.local_surfaces.begin(), patch.local_surfaces.end(),
                     [](const LocalSurface& surface) {
                       return surface.plane.valid;
                     });
}
bool mapPlanesMeetAtSharedBoundary(const LocalPlane& patch,
                                   const LocalPlane& neighbour, int dx, int dy,
                                   double max_step) {
  // 仅建图阶段用实际细面校验共享边；粗面锚点及其回收流程仍保持原有语义。
  if (!hasLocalSurfaces(patch) || !hasLocalSurfaces(neighbour)) {
    return planesMeetAtSharedBoundary(patch, neighbour, dx, dy, max_step);
  }
  const bool horizontal = dx != 0;
  const double start = horizontal ? std::max(patch.y, neighbour.y)
                                  : std::max(patch.x, neighbour.x);
  const double end = horizontal ? std::min(patch.y + patch.size, neighbour.y + neighbour.size)
                                : std::min(patch.x + patch.size, neighbour.x + neighbour.size);
  if (!(end > start)) return false;
  const double fine = std::max(1e-6, std::min(patch.surface_resolution,
                                               neighbour.surface_resolution));
  // 细面边界最多采样15处，避免粗块门禁按细格数量线性放大。
  const int samples = std::clamp(static_cast<int>(std::ceil((end - start) / fine)), 3, 15);
  const double patch_offset = std::min(.25 * patch.surface_resolution, .25 * patch.size);
  const double neighbour_offset = std::min(.25 * neighbour.surface_resolution,
                                            .25 * neighbour.size);
  int compared = 0;
  int continuous = 0;
  for (int sample = 0; sample < samples; ++sample) {
    const double along = start + (static_cast<double>(sample) + .5) * (end - start) / samples;
    double boundary_x = 0.0;
    double boundary_y = 0.0;
    double patch_x = 0.0;
    double patch_y = 0.0;
    double neighbour_x = 0.0;
    double neighbour_y = 0.0;
    if (horizontal) {
      boundary_x = dx > 0 ? patch.x + patch.size : patch.x;
      boundary_y = along;
      patch_x = boundary_x + (dx > 0 ? -patch_offset : patch_offset);
      neighbour_x = boundary_x + (dx > 0 ? neighbour_offset : -neighbour_offset);
      patch_y = neighbour_y = along;
    } else {
      boundary_x = along;
      boundary_y = dy > 0 ? patch.y + patch.size : patch.y;
      patch_y = boundary_y + (dy > 0 ? -patch_offset : patch_offset);
      neighbour_y = boundary_y + (dy > 0 ? neighbour_offset : -neighbour_offset);
      patch_x = neighbour_x = along;
    }
    const int patch_surface = patch.surfaceIndexAt(patch_x, patch_y);
    const int neighbour_surface = neighbour.surfaceIndexAt(neighbour_x, neighbour_y);
    if (patch_surface < 0 || neighbour_surface < 0) continue;
    const double patch_height = patch.heightFromSurface(boundary_x, boundary_y, patch_surface);
    const double neighbour_height = neighbour.heightFromSurface(
        boundary_x, boundary_y, neighbour_surface);
    if (!std::isfinite(patch_height) || !std::isfinite(neighbour_height)) continue;
    ++compared;
    if (std::fabs(patch_height - neighbour_height) <= max_step) ++continuous;
  }
  // 边界上没有足够的细面配对时，继续使用原始粗面门禁，不能凭局部单点放行。
  if (compared < 2) return planesMeetAtSharedBoundary(patch, neighbour, dx, dy, max_step);
  return continuous * 2 >= compared;
}
}
