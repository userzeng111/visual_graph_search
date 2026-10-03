#include "pcdnav/core.hpp"
#include "pcdnav/parallel.hpp"

#include <pcl/filters/filter.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>

#include <Eigen/Dense>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <limits>
#include <random>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#ifdef _OPENMP
#include <omp.h>
#endif

namespace pcdnav {
namespace {

using BucketKey = std::uint64_t;

constexpr std::uint8_t layerBit(std::uint8_t region) {
  return static_cast<std::uint8_t>(std::uint8_t{1} << region);
}

CloudPtr makeCloud() { return CloudPtr(new CloudT()); }

BucketKey bucketKey(int x, int y) {
  return (static_cast<BucketKey>(static_cast<std::uint32_t>(y)) << 32U) |
         static_cast<std::uint32_t>(x);
}

struct Bounds {
  double min_x = 0.0, max_x = 0.0, min_y = 0.0, max_y = 0.0;
  bool valid = false;
};

Bounds cloudBounds(const CloudPtr& cloud) {
  Bounds out;
  if (!cloud) return out;
  for (const auto& point : cloud->points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
        !std::isfinite(point.z)) {
      continue;
    }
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

bool normalAccepted(const Plane& plane, double min_normal_z) {
  const double nz = 1.0 / std::sqrt(1.0 + plane.a * plane.a + plane.b * plane.b);
  return std::isfinite(nz) && nz >= min_normal_z;
}

bool refinePlane(const CloudT& cloud, const std::vector<int>& ids, Plane& plane) {
  if (ids.size() < 3) return false;

  Eigen::Vector3d mean = Eigen::Vector3d::Zero();
  for (int id : ids) {
    const auto& point = cloud.points[static_cast<std::size_t>(id)];
    mean += Eigen::Vector3d(point.x, point.y, point.z);
  }
  mean /= static_cast<double>(ids.size());

  Eigen::Matrix2d normal = Eigen::Matrix2d::Zero();
  Eigen::Vector2d rhs = Eigen::Vector2d::Zero();
  for (int id : ids) {
    const auto& point = cloud.points[static_cast<std::size_t>(id)];
    const Eigen::Vector2d xy(point.x - mean.x(), point.y - mean.y());
    normal += xy * xy.transpose();
    rhs += xy * (point.z - mean.z());
  }
  if (std::fabs(normal.determinant()) < 1e-10) return false;

  const Eigen::Vector2d slope = normal.ldlt().solve(rhs);
  if (!slope.allFinite()) return false;
  plane.a = slope.x();
  plane.b = slope.y();
  plane.c = mean.z() - plane.a * mean.x() - plane.b * mean.y();
  return std::isfinite(plane.c);
}

std::vector<std::vector<int>> connectedCandidateClusters(
    const CloudT& cloud, const std::vector<int>& candidates, double tolerance,
    int min_inliers) {
  if (candidates.size() < static_cast<std::size_t>(min_inliers)) return {};
  auto candidate_cloud = makeCloud();
  candidate_cloud->reserve(candidates.size());
  for (int id : candidates) candidate_cloud->push_back(cloud.points[static_cast<std::size_t>(id)]);
  pcl::search::KdTree<PointT>::Ptr tree(new pcl::search::KdTree<PointT>);
  tree->setInputCloud(candidate_cloud);
  pcl::EuclideanClusterExtraction<PointT> extraction;
  extraction.setClusterTolerance(tolerance);
  extraction.setMinClusterSize(min_inliers);
  extraction.setMaxClusterSize(static_cast<int>(candidates.size()));
  extraction.setSearchMethod(tree);
  extraction.setInputCloud(candidate_cloud);
  std::vector<pcl::PointIndices> point_clusters;
  extraction.extract(point_clusters);

  std::vector<std::vector<int>> clusters;
  clusters.reserve(point_clusters.size());
  for (const auto& cluster : point_clusters) {
    std::vector<int> ids;
    ids.reserve(cluster.indices.size());
    for (int local : cluster.indices) {
      if (local >= 0 && static_cast<std::size_t>(local) < candidates.size()) {
        ids.push_back(candidates[static_cast<std::size_t>(local)]);
      }
    }
    if (ids.size() >= static_cast<std::size_t>(min_inliers)) clusters.push_back(std::move(ids));
  }
  return clusters;
}

double xyCoverageRatio(const CloudT& cloud, const std::vector<int>& inliers,
                       double patch_x, double patch_y, double patch_size,
                       double tolerance) {
  if (inliers.empty()) return 0.0;
  const int bins = std::max(1, static_cast<int>(std::ceil(patch_size / tolerance)));
  std::unordered_map<BucketKey, std::uint8_t> occupied;
  occupied.reserve(inliers.size());
  for (int id : inliers) {
    const auto& point = cloud.points[static_cast<std::size_t>(id)];
    const int x = std::max(0, std::min(bins - 1, static_cast<int>(
        std::floor((point.x - patch_x) / tolerance))));
    const int y = std::max(0, std::min(bins - 1, static_cast<int>(
        std::floor((point.y - patch_y) / tolerance))));
    occupied.emplace(bucketKey(x, y), 0);
  }
  return static_cast<double>(occupied.size()) /
         (static_cast<double>(bins) * static_cast<double>(bins));
}

using PatchIndex = std::unordered_map<BucketKey, std::size_t>;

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

bool mapPlanesMeetAtSharedBoundary(const LocalPlane& patch,
                                   const LocalPlane& neighbour, int dx, int dy,
                                   double max_step);

std::vector<std::uint8_t> usableAnchorPatches(
    const std::vector<LocalPlane>& patches, const PatchIndex& patch_index,
    const Bounds& bounds, const GroundOptions& options, bool use_local_boundary = false) {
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

bool hasFineFootprint(const CloudT& cloud, const std::vector<int>& ids,
                      const GroundOptions& options, int minimum_points) {
  if (ids.size() < static_cast<std::size_t>(minimum_points)) return false;
  double min_x = std::numeric_limits<double>::infinity();
  double max_x = -std::numeric_limits<double>::infinity();
  double min_y = std::numeric_limits<double>::infinity();
  double max_y = -std::numeric_limits<double>::infinity();
  for (int id : ids) {
    const auto& point = cloud.points[static_cast<std::size_t>(id)];
    min_x = std::min(min_x, static_cast<double>(point.x));
    max_x = std::max(max_x, static_cast<double>(point.x));
    min_y = std::min(min_y, static_cast<double>(point.y));
    max_y = std::max(max_y, static_cast<double>(point.y));
  }
  // 必须覆盖细格的一小块二维面积；单条墙线、同XY叠点和极小飞点团不能外推整格。
  const double minimum_span = std::max(1e-4, options.cluster_tolerance * 0.1);
  return std::isfinite(min_x) && std::isfinite(min_y) &&
         max_x - min_x >= minimum_span && max_y - min_y >= minimum_span;
}

bool fitLocalSurfacePlane(const CloudT& cloud, const std::vector<int>& ids,
                          const GroundOptions& options, Plane& surface) {
  if (ids.size() < static_cast<std::size_t>(options.min_inliers) ||
      !hasFineFootprint(cloud, ids, options, options.min_inliers) ||
      !refinePlane(cloud, ids, surface)) {
    return false;
  }
  double squared_error = 0.0;
  for (int id : ids) {
    const auto& point = cloud.points[static_cast<std::size_t>(id)];
    const double residual = point.z - surface.height(point.x, point.y);
    squared_error += residual * residual;
  }
  surface.inlier_ratio = 1.0;
  surface.rms = std::sqrt(squared_error / static_cast<double>(ids.size()));
  surface.valid = normalAccepted(surface, options.min_normal_z) &&
                  std::isfinite(surface.rms) && surface.rms <= options.max_rms;
  return surface.valid;
}

double planeNormalDot(const Plane& first, const Plane& second) {
  const double first_norm = std::sqrt(1.0 + first.a * first.a + first.b * first.b);
  const double second_norm = std::sqrt(1.0 + second.a * second.a + second.b * second.b);
  return (1.0 + first.a * second.a + first.b * second.b) /
         (first_norm * second_norm);
}

bool planeExplainsPoints(const CloudT& cloud, const Plane& plane,
                         const std::vector<int>& ids, double threshold) {
  if (!plane.valid || ids.empty()) return false;
  for (int id : ids) {
    const auto& point = cloud.points[static_cast<std::size_t>(id)];
    const double residual = point.z - plane.height(point.x, point.y);
    if (!std::isfinite(residual) || std::fabs(residual) > threshold) return false;
  }
  return true;
}

void buildLocalSurfaceRegion(LocalPlane& patch, const CloudT& cloud,
                             const std::vector<int>& ids,
                             const std::vector<int>& ransac_inliers,
                             const GroundOptions& options) {
  patch.surface_resolution = options.cluster_tolerance;
  patch.surface_cols = std::max(1, static_cast<int>(
      std::ceil(patch.size / patch.surface_resolution)));
  patch.surface_rows = patch.surface_cols;
  const std::size_t cell_count = static_cast<std::size_t>(patch.surface_cols) *
                                 patch.surface_rows;
  patch.local_surfaces.assign(cell_count, LocalSurface{});
  if (!patch.plane.valid || ransac_inliers.empty()) return;

  struct FineLayer {
    std::vector<int> ids;
    Plane plane;
    int seed_support = 0;
    // 严格层只保存粗RANSAC种子；常规层则是细格内完整的原始高度层。
    bool strict_only = false;
  };
  struct FineCell {
    std::vector<int> ids;
    std::vector<FineLayer> layers;
    // 即使本格严格点不足以独立拟合细面，也保留它作为同XY低层实测锚点。
    // 它不能单独放行地图，只用于阻断另一高度层沿邻格逐步爬入。
    std::vector<int> strict_ids;
  };
  std::vector<FineCell> cells(cell_count);
  const auto cellFor = [&](const PointT& point) {
    int col = static_cast<int>(std::floor((point.x - patch.x) /
                                          patch.surface_resolution));
    int row = static_cast<int>(std::floor((point.y - patch.y) /
                                          patch.surface_resolution));
    col = std::clamp(col, 0, patch.surface_cols - 1);
    row = std::clamp(row, 0, patch.surface_rows - 1);
    return static_cast<std::size_t>(row) * patch.surface_cols + col;
  };
  for (int id : ids) cells[cellFor(cloud.points[static_cast<std::size_t>(id)])].ids.push_back(id);

  std::unordered_map<int, std::uint8_t> strict_seed_ids;
  strict_seed_ids.reserve(ransac_inliers.size());
  for (int id : ransac_inliers) {
    const auto& point = cloud.points[static_cast<std::size_t>(id)];
    if (std::fabs(point.z - patch.plane.height(point.x, point.y)) <=
        options.classification_threshold) {
      strict_seed_ids.emplace(id, 0);
    }
  }
  const int minimum = options.min_inliers;
  for (auto& cell : cells) {
    std::sort(cell.ids.begin(), cell.ids.end(), [&](int left, int right) {
      const auto& left_point = cloud.points[static_cast<std::size_t>(left)];
      const auto& right_point = cloud.points[static_cast<std::size_t>(right)];
      return left_point.z - patch.plane.height(left_point.x, left_point.y) <
             right_point.z - patch.plane.height(right_point.x, right_point.y);
    });
    std::size_t begin = 0;
    while (begin < cell.ids.size()) {
      std::size_t end = begin + 1;
      while (end < cell.ids.size()) {
        const auto& current = cloud.points[static_cast<std::size_t>(cell.ids[end])];
        const auto& previous = cloud.points[static_cast<std::size_t>(cell.ids[end - 1])];
        const double current_residual = current.z - patch.plane.height(current.x, current.y);
        const double previous_residual = previous.z - patch.plane.height(previous.x, previous.y);
        if (current_residual - previous_residual > options.classification_threshold) break;
        ++end;
      }
      if (end - begin >= 3U) {
        FineLayer layer;
        layer.ids.assign(cell.ids.begin() + static_cast<std::ptrdiff_t>(begin),
                         cell.ids.begin() + static_cast<std::ptrdiff_t>(end));
        for (int id : layer.ids) {
          if (strict_seed_ids.find(id) != strict_seed_ids.end()) ++layer.seed_support;
        }
        // 低采样层先保留原始二维证据，只有与相邻已验证面逐点连续时才会生长。
        if (hasFineFootprint(cloud, layer.ids, options, 3)) {
          fitLocalSurfacePlane(cloud, layer.ids, options, layer.plane);
          cell.layers.push_back(std::move(layer));
        }
      }
      begin = end;
    }
  }

  // 种子只由严格RANSAC内点组成。墙脚与地面在同一细格且高度连续时，不能因
  // 整格最小二乘混入墙点而失去地面种子。
  for (auto& cell : cells) {
    FineLayer strict;
    strict.strict_only = true;
    for (int id : cell.ids) {
      if (strict_seed_ids.find(id) != strict_seed_ids.end()) {
        strict.ids.push_back(id);
        cell.strict_ids.push_back(id);
      }
    }
    strict.seed_support = static_cast<int>(strict.ids.size());
    if (fitLocalSurfacePlane(cloud, strict.ids, options, strict.plane)) {
      cell.layers.push_back(std::move(strict));
    }
  }

  // 先记录种子，再逐个未访问种子展开。不能在扫描时预占所有种子：否则同一
  // 连续地面会被拆成彼此独立的分量，3x3 局部拟合便只剩一个细格。
  std::vector<int> seed_layer(cell_count, -1);
  for (std::size_t cell_id = 0; cell_id < cell_count; ++cell_id) {
    const int row = static_cast<int>(cell_id / patch.surface_cols);
    const int col = static_cast<int>(cell_id % patch.surface_cols);
    const double center_x = patch.x + (col + .5) * patch.surface_resolution;
    const double center_y = patch.y + (row + .5) * patch.surface_resolution;
    int seed = -1;
    double lowest = std::numeric_limits<double>::infinity();
    for (std::size_t layer_id = 0; layer_id < cells[cell_id].layers.size(); ++layer_id) {
      const auto& layer = cells[cell_id].layers[layer_id];
      const double height = layer.plane.height(center_x, center_y);
      const double coarse = patch.plane.height(center_x, center_y);
      const bool strict_seed = layer.seed_support >= minimum &&
                               std::fabs(height - coarse) <=
                                   options.classification_threshold;
      if (!layer.plane.valid || !strict_seed ||
          !planeExplainsPoints(cloud, layer.plane, layer.ids,
                               options.classification_threshold) ||
          !std::isfinite(height) || height >= lowest) {
        continue;
      }
      seed = static_cast<int>(layer_id);
      lowest = height;
    }
    if (seed >= 0) {
      seed_layer[cell_id] = seed;
    }
  }

  const auto completeLayerForPlane = [&](std::size_t cell_id,
                                         const Plane& candidate) -> const FineLayer* {
    // 细面写入前必须由目标格完整同层原始点支撑。候选的初始窄条只用于
    // 从父面过渡到折坡；不能单独成为最终局部面依据。
    for (const auto& layer : cells[cell_id].layers) {
      if (layer.strict_only || layer.ids.empty()) continue;
      if (planeExplainsPoints(cloud, candidate, layer.ids,
                              options.classification_threshold)) {
        return &layer;
      }
    }
    return nullptr;
  };

  const auto conflictsWithAdjacentStrictAnchor = [&](std::size_t target,
                                                       const Plane& candidate) {
    const auto& target_strict = cells[target].strict_ids;
    if (target_strict.empty() || !candidate.valid ||
        planeExplainsPoints(cloud, candidate, target_strict,
                            options.classification_threshold)) {
      return false;
    }
    const int row = static_cast<int>(target / patch.surface_cols);
    const int col = static_cast<int>(target % patch.surface_cols);
    for (const auto& offset : {std::pair<int, int>{-1, 0},
                               std::pair<int, int>{1, 0},
                               std::pair<int, int>{0, -1},
                               std::pair<int, int>{0, 1}}) {
      const int neighbour_col = col + offset.first;
      const int neighbour_row = row + offset.second;
      if (neighbour_col < 0 || neighbour_row < 0 ||
          neighbour_col >= patch.surface_cols || neighbour_row >= patch.surface_rows) {
        continue;
      }
      const std::size_t neighbour =
          static_cast<std::size_t>(neighbour_row) * patch.surface_cols + neighbour_col;
      const int anchor = seed_layer[neighbour];
      if (anchor < 0) continue;
      const auto& anchor_plane =
          cells[neighbour].layers[static_cast<std::size_t>(anchor)].plane;
      // 相邻面和本格实际严格点属于同一低层，候选却不能解释该点时，
      // 候选只能是另一高度层，不能让区域生长覆盖低层证据。
      if (planeExplainsPoints(cloud, anchor_plane, target_strict,
                              options.classification_threshold)) {
        return true;
      }
    }
    return false;
  };

  std::vector<int> chosen(cell_count, -1);
  std::vector<int> component(cell_count, -1);
  std::vector<std::vector<int>> accepted_ids(cell_count);
  std::vector<Plane> accepted_planes(cell_count);
  int next_component = 0;

  const auto verifiedPlane = [&](std::size_t center, int target_component,
                                 Plane& plane, int& support) {
    const int row = static_cast<int>(center / patch.surface_cols);
    const int col = static_cast<int>(center % patch.surface_cols);
    std::vector<int> support_ids;
    for (int dr = -1; dr <= 1; ++dr) {
      for (int dc = -1; dc <= 1; ++dc) {
        const int rr = row + dr;
        const int cc = col + dc;
        if (rr < 0 || cc < 0 || rr >= patch.surface_rows || cc >= patch.surface_cols) continue;
        const std::size_t other = static_cast<std::size_t>(rr) * patch.surface_cols + cc;
        if (component[other] != target_component || chosen[other] < 0) continue;
        const auto& accepted = accepted_ids[other];
        support_ids.insert(support_ids.end(), accepted.begin(), accepted.end());
      }
    }
    support = static_cast<int>(support_ids.size());
    return fitLocalSurfacePlane(cloud, support_ids, options, plane);
  };
  for (std::size_t root = 0; root < cell_count; ++root) {
    if (seed_layer[root] < 0 || chosen[root] >= 0) continue;
    const int current_component = next_component++;
    chosen[root] = seed_layer[root];
    component[root] = current_component;
    accepted_ids[root] =
        cells[root].layers[static_cast<std::size_t>(seed_layer[root])].ids;
    const Plane& seed_plane =
        cells[root].layers[static_cast<std::size_t>(seed_layer[root])].plane;
    if (const FineLayer* complete = completeLayerForPlane(root, seed_plane)) {
      accepted_ids[root] = complete->ids;
    }
    accepted_planes[root] = planeExplainsPoints(
        cloud, seed_plane, accepted_ids[root], options.classification_threshold)
                                ? seed_plane
                                : patch.plane;
    std::vector<std::size_t> queue{root};
    queue.reserve(cell_count);
    for (std::size_t head = 0; head < queue.size(); ++head) {
      const std::size_t current = queue[head];
      Plane current_plane;
      int current_support = 0;
      if (!verifiedPlane(current, current_component, current_plane, current_support) ||
          !planeExplainsPoints(cloud, current_plane, accepted_ids[current],
                               options.classification_threshold)) {
        current_plane = accepted_planes[current];
      }
      const int row = static_cast<int>(current / patch.surface_cols);
      const int col = static_cast<int>(current % patch.surface_cols);
      for (const auto& offset : {std::pair<int, int>{-1, 0},
                                 std::pair<int, int>{1, 0},
                                 std::pair<int, int>{0, -1},
                                 std::pair<int, int>{0, 1}}) {
        const int next_col = col + offset.first;
        const int next_row = row + offset.second;
        if (next_col < 0 || next_row < 0 || next_col >= patch.surface_cols ||
            next_row >= patch.surface_rows) {
          continue;
        }
        const std::size_t next = static_cast<std::size_t>(next_row) * patch.surface_cols + next_col;
        if (chosen[next] >= 0) continue;
        const double center_x = patch.x + (next_col + .5) * patch.surface_resolution;
        const double center_y = patch.y + (next_row + .5) * patch.surface_resolution;
        const double boundary_x = offset.first == 0
                                      ? center_x
                                      : patch.x + (std::max(col, next_col) * patch.surface_resolution);
        const double boundary_y = offset.second == 0
                                      ? center_y
                                      : patch.y + (std::max(row, next_row) * patch.surface_resolution);
        int best = -1;
        double best_residual = std::numeric_limits<double>::infinity();
        std::vector<int> candidate_ids;
        // 目标格已有严格低层种子时，必须沿该同层种子接续，不能由另一条高层
        // 路径从混层原云里挑出不同高度带并覆盖它。
        const std::vector<int>& source_ids = seed_layer[next] >= 0
            ? cells[next].layers[static_cast<std::size_t>(seed_layer[next])].ids
            : cells[next].ids;
        candidate_ids.reserve(source_ids.size());
        double maximum_residual = 0.0;
        for (int point_id : source_ids) {
          const auto& candidate_point = cloud.points[static_cast<std::size_t>(point_id)];
          const double residual = std::fabs(
              candidate_point.z - current_plane.height(candidate_point.x, candidate_point.y));
          if (!std::isfinite(residual) || residual > options.classification_threshold) continue;
          candidate_ids.push_back(point_id);
          maximum_residual = std::max(maximum_residual, residual);
        }
        // 每个接纳细格都需要自己的二维观测；仅靠邻面外推不能填出自由区域。
        if (!hasFineFootprint(cloud, candidate_ids, options, 3)) continue;
        Plane candidate_plane;
        bool candidate_valid = fitLocalSurfacePlane(cloud, candidate_ids, options,
                                                     candidate_plane);
        if (candidate_valid && !planeExplainsPoints(
                                   cloud, candidate_plane, candidate_ids,
                                   options.classification_threshold)) {
          candidate_valid = false;
        }
        if (candidate_valid) {
          const FineLayer* complete = completeLayerForPlane(next, candidate_plane);
          if (complete) {
            candidate_ids = complete->ids;
            if (!fitLocalSurfacePlane(cloud, candidate_ids, options, candidate_plane) ||
                !planeExplainsPoints(cloud, candidate_plane, candidate_ids,
                                    options.classification_threshold)) {
              // 完整层重拟合失败时，父面未必能解释层内远侧点；直接拒绝，
              // 避免把完整层与窄条回退状态混用。
              continue;
            }
          }
        }
        if (candidate_valid) {
          const double boundary_residual = std::fabs(
              candidate_plane.height(boundary_x, boundary_y) -
              current_plane.height(boundary_x, boundary_y));
          if (planeNormalDot(current_plane, candidate_plane) < options.min_normal_z ||
              boundary_residual > options.classification_threshold) {
            continue;
          }
          maximum_residual = std::max(maximum_residual, boundary_residual);
        }
        const Plane& proposed_plane = candidate_valid ? candidate_plane : current_plane;
        if (conflictsWithAdjacentStrictAnchor(next, proposed_plane)) continue;
        if (maximum_residual < best_residual) {
          best = 0;
          best_residual = maximum_residual;
          accepted_ids[next] = std::move(candidate_ids);
          accepted_planes[next] = candidate_valid ? candidate_plane : current_plane;
        }
        if (best >= 0) {
          chosen[next] = best;
          component[next] = current_component;
          queue.push_back(next);
        }
      }
    }
  }
  for (std::size_t cell = 0; cell < cell_count; ++cell) {
    if (chosen[cell] < 0) continue;
    Plane local_plane;
    int support = 0;
    if (!verifiedPlane(cell, component[cell], local_plane, support) ||
        !planeExplainsPoints(cloud, local_plane, accepted_ids[cell],
                             options.classification_threshold)) {
      local_plane = accepted_planes[cell];
      support = static_cast<int>(accepted_ids[cell].size());
    }
    patch.local_surfaces[cell] = {local_plane, support};
  }
}

bool hasLocalSurfaces(const LocalPlane& patch) {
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

Plane fitPatchPlane(const CloudT& cloud, const std::vector<int>& candidates,
                    const GroundOptions& options, std::uint32_t seed,
                    std::vector<int>& final_inliers) {
  Plane best;
  if (candidates.size() < static_cast<std::size_t>(options.min_inliers)) {
    return best;
  }

  std::mt19937 rng(seed);
  std::uniform_int_distribution<int> pick(0,
                                          static_cast<int>(candidates.size()) - 1);
  std::vector<int> best_inliers;
  const int rounds = std::max(1, options.iterations);
  for (int iteration = 0; iteration < rounds; ++iteration) {
    const int i = pick(rng);
    const int j = pick(rng);
    const int k = pick(rng);
    if (i == j || i == k || j == k) continue;

    const auto& p0 = cloud.points[static_cast<std::size_t>(candidates[i])];
    const auto& p1 = cloud.points[static_cast<std::size_t>(candidates[j])];
    const auto& p2 = cloud.points[static_cast<std::size_t>(candidates[k])];
    const double v1x = p1.x - p0.x;
    const double v1y = p1.y - p0.y;
    const double v1z = p1.z - p0.z;
    const double v2x = p2.x - p0.x;
    const double v2y = p2.y - p0.y;
    const double v2z = p2.z - p0.z;
    const double nx = v1y * v2z - v1z * v2y;
    const double ny = v1z * v2x - v1x * v2z;
    const double nz = v1x * v2y - v1y * v2x;
    if (std::fabs(nz) < 1e-12) continue;

    Plane sample;
    sample.a = -nx / nz;
    sample.b = -ny / nz;
    sample.c = p0.z - sample.a * p0.x - sample.b * p0.y;
    if (!normalAccepted(sample, options.min_normal_z)) continue;

    std::vector<int> inliers;
    inliers.reserve(candidates.size());
    for (int id : candidates) {
      const auto& point = cloud.points[static_cast<std::size_t>(id)];
      if (std::fabs(point.z - sample.height(point.x, point.y)) <=
          options.inlier_threshold) {
        inliers.push_back(id);
      }
    }
    if (inliers.size() > best_inliers.size()) {
      best = sample;
      best_inliers = std::move(inliers);
    }
  }

  if (best_inliers.size() < static_cast<std::size_t>(options.min_inliers) ||
      !refinePlane(cloud, best_inliers, best)) {
    return Plane{};
  }

  final_inliers.clear();
  final_inliers.reserve(candidates.size());
  for (int id : candidates) {
    const auto& point = cloud.points[static_cast<std::size_t>(id)];
    if (std::fabs(point.z - best.height(point.x, point.y)) <=
        options.inlier_threshold) {
      final_inliers.push_back(id);
    }
  }
  if (final_inliers.size() < static_cast<std::size_t>(options.min_inliers) ||
      !refinePlane(cloud, final_inliers, best)) {
    return Plane{};
  }

  double squared_error = 0.0;
  for (int id : final_inliers) {
    const auto& point = cloud.points[static_cast<std::size_t>(id)];
    const double residual = point.z - best.height(point.x, point.y);
    squared_error += residual * residual;
  }
  best.inlier_ratio = static_cast<double>(final_inliers.size()) /
                      static_cast<double>(candidates.size());
  best.rms = std::sqrt(squared_error / static_cast<double>(final_inliers.size()));
  best.valid = normalAccepted(best, options.min_normal_z) &&
               std::isfinite(best.rms) && best.rms <= options.max_rms &&
               best.inlier_ratio >= options.min_inlier_ratio;
  return best;
}

void makeUnknownCostmap(Costmap& map) {
  map.rows = 1;
  map.cols = 1;
  map.region.assign(1, 5);
  map.lethal.assign(1, 1);
  map.inflated.assign(1, 0);
  map.base_region.assign(1, 5);
  map.layer_mask.assign(1, layerBit(5));
  map.unclassified.assign(1, 0);
  map.occupied.assign(1, 0);
  map.ground_z.assign(1, missingHeight);
  map.reference_ground_z.assign(1, missingHeight);
  map.ceiling_z.assign(1, missingHeight);
  map.non_low_ceiling_z.assign(1, missingHeight);
  map.cost.assign(1, 100.0);
  map.ground_patch.assign(1, -1);
  map.ground_surface.assign(1, -1);
  map.ground_model_cell.assign(1, -1);
  map.ground_evidence.assign(1, 0);
  map.low_points = makeCloud();
  map.body_points = makeCloud();
  map.high_points = makeCloud();
  map.unclassified_points = makeCloud();
  map.normalized_ground_points = makeCloud();
  map.removed_ghost_points = makeCloud();
}

int firstCellInside(double start, double origin, double resolution) {
  return static_cast<int>(std::ceil((start - origin) / resolution - 0.5));
}

int lastCellInside(double end, double origin, double resolution) {
  return static_cast<int>(std::ceil((end - origin) / resolution - 0.5)) - 1;
}

}  // namespace

CloudPtr loadPcd(const std::string& path) {
  auto loaded = makeCloud();
  if (pcl::io::loadPCDFile<PointT>(path, *loaded) < 0) {
    throw std::runtime_error("无法读取 PCD: " + path);
  }
  auto cloud = makeCloud();
  std::vector<int> kept;
  pcl::removeNaNFromPointCloud(*loaded, *cloud, kept);
  if (cloud->empty()) throw std::runtime_error("PCD 不包含有效点: " + path);
  return cloud;
}

CloudPtr voxelDownsample(const CloudPtr& in, double leaf) {
  if (!in) return makeCloud();
  if (!std::isfinite(leaf) || leaf <= 0.0) return in;
  auto out = makeCloud();
  pcl::VoxelGrid<PointT> filter;
  filter.setInputCloud(in);
  filter.setLeafSize(static_cast<float>(leaf), static_cast<float>(leaf),
                     static_cast<float>(leaf));
  filter.filter(*out);
  return out;
}

CloudPtr removeIsolatedPoints(const CloudPtr& in, double radius, int min_neighbors,
                              CloudPtr& rejected, int threads,
                              std::vector<int>* kept_indices) {
  if (!std::isfinite(radius) || radius <= 0.0 || min_neighbors < 1) {
    throw std::invalid_argument("孤立点滤波参数无效");
  }
  const int thread_count = processingThreadCount(threads);
  rejected = makeCloud();
  if (kept_indices) kept_indices->clear();
  if (!in || in->empty()) return makeCloud();

  if (in->size() > static_cast<std::size_t>(std::numeric_limits<int>::max())) {
    throw std::length_error("点云超过 PCL 整数索引范围");
  }
  std::size_t finite_count = 0;
  for (const auto& point : in->points) {
    if (std::isfinite(point.x) && std::isfinite(point.y) &&
        std::isfinite(point.z)) ++finite_count;
  }

  auto filtered = makeCloud();
  filtered->reserve(finite_count);
  rejected->reserve(finite_count);
  if (kept_indices) kept_indices->reserve(finite_count);
  if (finite_count == 0) return filtered;

  // PCL ROR 要求 min_neighbors 个其他点，K 查询还包含查询点本身。
  const std::size_t required = static_cast<std::size_t>(min_neighbors) + 1U;
  std::vector<std::uint8_t> keep(in->size(), 0);
  if (required <= finite_count) {
    pcl::search::KdTree<PointT>::Ptr tree(new pcl::search::KdTree<PointT>(false));
    tree->setInputCloud(in);
    const double radius_squared = radius * radius;
    const bool dense = in->is_dense;
    const auto query = [&](std::size_t index, std::vector<int>& neighbours,
                           std::vector<float>& squared_distances) {
      const PointT& point = in->points[index];
      if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
          !std::isfinite(point.z)) return;
      if (dense) {
        const int found = tree->nearestKSearch(
            point, static_cast<int>(required), neighbours, squared_distances);
        keep[index] = found >= static_cast<int>(required) &&
                              static_cast<double>(squared_distances[required - 1U]) <=
                                  radius_squared
                          ? 1
                          : 0;
      } else {
        // 与 PCL ROR 非 dense 分支相同，交给 radiusSearch 处理半径边界精度。
        const int found = tree->radiusSearch(
            point, radius, neighbours, squared_distances,
            static_cast<unsigned int>(required));
        keep[index] = found >= static_cast<int>(required) ? 1 : 0;
      }
    };

    std::vector<std::vector<int>> neighbours_by_thread;
    std::vector<std::vector<float>> distances_by_thread;
    neighbours_by_thread.reserve(static_cast<std::size_t>(thread_count));
    distances_by_thread.reserve(static_cast<std::size_t>(thread_count));
    for (int thread = 0; thread < thread_count; ++thread) {
      neighbours_by_thread.emplace_back(required);
      distances_by_thread.emplace_back(required);
    }
    std::vector<std::exception_ptr> query_errors(
        static_cast<std::size_t>(thread_count));
#ifdef _OPENMP
#pragma omp parallel num_threads(thread_count)
    {
      const std::size_t thread = static_cast<std::size_t>(omp_get_thread_num());
#pragma omp for schedule(static)
      for (std::int64_t index = 0;
           index < static_cast<std::int64_t>(in->size()); ++index) {
        if (query_errors[thread]) continue;
        try {
          query(static_cast<std::size_t>(index), neighbours_by_thread[thread],
                distances_by_thread[thread]);
        } catch (...) {
          query_errors[thread] = std::current_exception();
        }
      }
    }
#else
    (void)thread_count;
    for (std::size_t index = 0; index < in->size(); ++index) {
      query(index, neighbours_by_thread[0], distances_by_thread[0]);
    }
#endif
    for (const auto& error : query_errors) {
      if (error) std::rethrow_exception(error);
    }
  }

  // 稳定压缩保持点序；非有限点已在上游 load 阶段剔除，这里防止异常输入污染搜索树。
  for (std::size_t index = 0; index < in->size(); ++index) {
    const auto& point = in->points[index];
    if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
        !std::isfinite(point.z)) continue;
    if (keep[index] != 0) {
      filtered->push_back(point);
      if (kept_indices) kept_indices->push_back(static_cast<int>(index));
    } else {
      rejected->push_back(point);
    }
  }
  filtered->is_dense = true;
  rejected->is_dense = true;
  return filtered;
}

void filterNonGroundPoints(GroundResult& ground,
                           const PipelineOptions& options) {
  if (!ground.obstacles) ground.obstacles = makeCloud();
  ground.obstacles_before_noise = ground.obstacles;
  ground.post_noise_rejected = makeCloud();
  if (!options.enable_post_noise_filter || ground.obstacles->empty()) {
    ground.post_noise_ms = 0;
    return;
  }
  if (!ground.relative || ground.relative->size() != ground.obstacles->size()) {
    throw std::runtime_error("非地面点与相对高度数据未按原顺序对齐");
  }

  const auto started = std::chrono::steady_clock::now();
  std::vector<int> kept_indices;
  ground.obstacles = removeIsolatedPoints(
      ground.obstacles, options.post_noise_radius,
      options.post_noise_min_neighbors, ground.post_noise_rejected,
      options.processing_threads, &kept_indices);
  auto filtered_relative = makeCloud();
  filtered_relative->reserve(kept_indices.size());
  filtered_relative->is_dense = ground.relative->is_dense;
  for (const int index : kept_indices) {
    filtered_relative->push_back(
        ground.relative->points[static_cast<std::size_t>(index)]);
  }
  ground.relative = std::move(filtered_relative);
  ground.post_noise_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::steady_clock::now() - started).count();
}

DebugStages preparePointCloud(const CloudPtr& input, const PipelineOptions& options,
                              const std::vector<double>& roi,
                              const PipelineStageCallback& on_stage) {
  using Clock = std::chrono::steady_clock;
  if (!std::isfinite(options.voxel_size) || options.voxel_size < 0.0) {
    throw std::invalid_argument("体素降采样尺寸必须是非负有限数值");
  }
  const auto report = [&](const std::string& stage, Clock::time_point started,
                          bool skipped, std::size_t input_count,
                          std::size_t output_count) {
    if (!on_stage) return;
    PipelineStageRecord record;
    record.stage = stage;
    record.elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        Clock::now() - started).count();
    record.skipped = skipped;
    record.input_count = input_count;
    record.output_count = output_count;
    on_stage(record);
  };

  DebugStages stages;
  stages.raw = input ? input : makeCloud();
  if (!roi.empty()) {
    if (roi.size() != 4 || !std::all_of(roi.begin(), roi.end(),
                                        [](double value) { return std::isfinite(value); }) ||
        roi[0] >= roi[2] || roi[1] >= roi[3]) {
      throw std::invalid_argument("局部范围应为有限的 xmin,ymin,xmax,ymax");
    }
    const auto started = Clock::now();
    const std::size_t input_count = stages.raw->size();
    CloudPtr cropped = makeCloud();
    cropped->reserve(input_count);
    for (const auto& point : stages.raw->points) {
      if (point.x >= roi[0] && point.y >= roi[1] &&
          point.x <= roi[2] && point.y <= roi[3]) {
        cropped->push_back(point);
      }
    }
    if (cropped->empty()) throw std::runtime_error("选定的离线区域内没有点云");
    stages.raw = std::move(cropped);
    report("roi", started, false, input_count, stages.raw->size());
  } else {
    report("roi", Clock::now(), true, stages.raw->size(), stages.raw->size());
  }

  const auto voxel_started = Clock::now();
  const std::size_t voxel_input = stages.raw->size();
  stages.voxel = voxelDownsample(stages.raw, options.voxel_size);
  report("voxel", voxel_started, options.voxel_size == 0.0,
         voxel_input, stages.voxel->size());

  const auto noise_started = Clock::now();
  const std::size_t noise_input = stages.voxel->size();
  if (options.enable_noise_filter) {
    stages.filtered = removeIsolatedPoints(stages.voxel, options.noise_radius,
                                            options.noise_min_neighbors, stages.rejected,
                                            options.processing_threads);
  } else {
    stages.filtered = stages.voxel;
    stages.rejected = makeCloud();
  }
  report("noise", noise_started, !options.enable_noise_filter,
         noise_input, stages.filtered->size());
  return stages;
}

GroundResult fitLocalGround(const CloudPtr& cloud, const GroundOptions& options,
                            int threads) {
  const int thread_count = processingThreadCount(threads);
  if (!std::isfinite(options.voxel_xy) || options.voxel_xy <= 0.0 ||
      !std::isfinite(options.inlier_threshold) || options.inlier_threshold <= 0.0 ||
      !std::isfinite(options.classification_threshold) ||
      options.classification_threshold <= 0.0 ||
      options.classification_threshold > options.inlier_threshold ||
      !std::isfinite(options.min_inlier_ratio) || options.min_inlier_ratio <= 0.0 ||
      options.min_inlier_ratio > 1.0 || !std::isfinite(options.min_coverage_ratio) ||
      options.min_coverage_ratio <= 0.0 || options.min_coverage_ratio > 1.0 ||
      !std::isfinite(options.cluster_tolerance) || options.cluster_tolerance <= 0.0 ||
      options.min_inliers < 3 || !std::isfinite(options.max_rms) ||
      options.max_rms < 0.0 || options.min_normal_z <= 0.0 ||
      options.min_normal_z > 1.0) {
    throw std::invalid_argument("局部地面参数无效");
  }

  GroundResult result;
  if (!cloud || cloud->empty()) return result;
  const Bounds bounds = cloudBounds(cloud);
  if (!bounds.valid) return result;

  std::unordered_map<BucketKey, std::vector<int>> buckets;
  buckets.reserve(cloud->size() / 32U + 1U);
  for (std::size_t i = 0; i < cloud->size(); ++i) {
    const auto& point = cloud->points[i];
    if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
        !std::isfinite(point.z)) {
      continue;
    }
    const int x = static_cast<int>(
        std::floor((static_cast<double>(point.x) - bounds.min_x) / options.voxel_xy));
    const int y = static_cast<int>(
        std::floor((static_cast<double>(point.y) - bounds.min_y) / options.voxel_xy));
    buckets[bucketKey(x, y)].push_back(static_cast<int>(i));
  }

  std::vector<BucketKey> keys;
  keys.reserve(buckets.size());
  for (const auto& bucket : buckets) keys.push_back(bucket.first);
  std::sort(keys.begin(), keys.end());

  result.candidates->reserve(cloud->size() / 3U);
  result.ground->reserve(cloud->size() / 2U);
  result.obstacles->reserve(cloud->size() / 4U);
  result.relative->reserve(cloud->size() / 4U);
  const double percentile = std::clamp(options.low_percentile, 0.0, 100.0);
  const float candidate_band = static_cast<float>(
      std::min(0.05, std::max(0.01, options.inlier_threshold * 0.5)));
  const auto selectPlane = [&](const LocalPlane& patch, const std::vector<int>& ids,
                               BucketKey key, double attempt_percentile,
                               std::vector<int>* candidate_output,
                               std::vector<int>& selected_inliers) {
    std::vector<float> heights;
    heights.reserve(ids.size());
    for (int id : ids) heights.push_back(cloud->points[static_cast<std::size_t>(id)].z);
    std::sort(heights.begin(), heights.end());
    const double clamped_percentile = std::clamp(attempt_percentile, 0.0, 100.0);
    const std::size_t q = static_cast<std::size_t>(std::floor(
        clamped_percentile * static_cast<double>(heights.size() - 1) / 100.0));
    const float threshold = heights[q] + candidate_band;
    std::vector<int> low_candidates;
    low_candidates.reserve(ids.size() / 3U + 1U);
    for (int id : ids) {
      const auto& point = cloud->points[static_cast<std::size_t>(id)];
      if (point.z <= threshold) low_candidates.push_back(id);
    }
    if (candidate_output) {
      candidate_output->insert(candidate_output->end(), low_candidates.begin(),
                               low_candidates.end());
    }
    Plane selected;
    selected_inliers.clear();
    const auto clusters = connectedCandidateClusters(
        *cloud, low_candidates, options.cluster_tolerance, options.min_inliers);
    double selected_height = std::numeric_limits<double>::infinity();
    for (std::size_t cluster_id = 0; cluster_id < clusters.size(); ++cluster_id) {
      std::vector<int> trial_inliers;
      Plane trial = fitPatchPlane(
          *cloud, clusters[cluster_id], options,
          static_cast<std::uint32_t>(key ^ (key >> 32U) ^
                                     (0x9e3779b9U + static_cast<std::uint32_t>(cluster_id))),
          trial_inliers);
      if (!trial.valid || xyCoverageRatio(*cloud, trial_inliers, patch.x, patch.y,
                                          patch.size, options.cluster_tolerance) <
                              options.min_coverage_ratio) {
        continue;
      }
      const double height = trial.height(patch.x + patch.size * 0.5,
                                         patch.y + patch.size * 0.5);
      if (!selected.valid || height < selected_height - 1e-9 ||
          (std::fabs(height - selected_height) <= 1e-9 &&
           trial_inliers.size() > selected_inliers.size())) {
        selected = trial;
        selected_inliers = std::move(trial_inliers);
        selected_height = height;
      }
    }
    return selected;
  };

  std::vector<const std::vector<int>*> ids_by_patch(keys.size(), nullptr);
  std::vector<std::vector<int>> inliers_by_patch(keys.size());
  std::vector<std::vector<int>> candidate_ids_by_patch(keys.size());
  result.patches.resize(keys.size());
  std::vector<std::exception_ptr> fit_errors(keys.size());
#ifdef _OPENMP
#pragma omp parallel for schedule(dynamic) num_threads(thread_count) if(thread_count > 1)
#endif
  for (long long patch_index_raw = 0;
       patch_index_raw < static_cast<long long>(keys.size()); ++patch_index_raw) {
    const std::size_t patch_id = static_cast<std::size_t>(patch_index_raw);
    try {
      const BucketKey key = keys[patch_id];
      const auto bucket_it = buckets.find(key);
      const auto& ids = bucket_it->second;
      const int bx = static_cast<int>(static_cast<std::uint32_t>(key));
      const int by = static_cast<int>(key >> 32U);
      LocalPlane patch;
      patch.x = bounds.min_x + static_cast<double>(bx) * options.voxel_xy;
      patch.y = bounds.min_y + static_cast<double>(by) * options.voxel_xy;
      patch.size = options.voxel_xy;
      patch.points = static_cast<int>(ids.size());
      // 调试候选按 patch 暂存，稍后按排序后的 key 合并，保持输出稳定。
      patch.plane = selectPlane(patch, ids, key, percentile,
                                &candidate_ids_by_patch[patch_id],
                                inliers_by_patch[patch_id]);
      patch.inliers = static_cast<int>(inliers_by_patch[patch_id].size());
      result.patches[patch_id] = std::move(patch);
      ids_by_patch[patch_id] = &ids;
    } catch (...) {
      fit_errors[patch_id] = std::current_exception();
    }
  }
  for (const auto& error : fit_errors) {
    if (error) std::rethrow_exception(error);
  }
  std::size_t candidate_count = 0;
  for (const auto& ids : candidate_ids_by_patch) candidate_count += ids.size();
  result.candidates->reserve(candidate_count);
  for (auto& candidate_ids : candidate_ids_by_patch) {
    for (int id : candidate_ids) {
      result.candidates->push_back(cloud->points[static_cast<std::size_t>(id)]);
    }
    std::vector<int>().swap(candidate_ids);
  }

  // 先固定首次拟合得到的锚点。回收面永远不会参与锚点的可用性判断。
  const PatchIndex patch_index = makePatchIndex(result.patches, bounds, options.voxel_xy);
  const std::vector<std::uint8_t> usable_anchor = usableAnchorPatches(
      result.patches, patch_index, bounds, options);
  for (std::size_t patch_id = 0; patch_id < result.patches.size(); ++patch_id) {
    auto& patch = result.patches[patch_id];
    if (patch.plane.valid) continue;
    const auto& ids = *ids_by_patch[patch_id];
    for (double recovery_percentile : {percentile / 3.0, percentile / 6.0}) {
      if (recovery_percentile <= 0.0) continue;
      std::vector<int> recovered_inliers;
      const Plane recovered_plane = selectPlane(
          patch, ids, keys[patch_id], recovery_percentile, nullptr, recovered_inliers);
      if (!recovered_plane.valid) continue;
      LocalPlane recovered = patch;
      recovered.plane = recovered_plane;
      recovered.inliers = static_cast<int>(recovered_inliers.size());
      recovered.recovered = true;
      if (!hasContinuousAnchor(recovered, patch_index, result.patches, usable_anchor,
                               bounds, options)) {
        continue;
      }
      patch = std::move(recovered);
      inliers_by_patch[patch_id] = std::move(recovered_inliers);
      break;
    }
  }

  // 局部面只读初次严格种子和这一次 RANSAC 支持内点，后续分类不会反向扩张它。
  if (options.enable_surface_growth) {
    std::vector<std::exception_ptr> surface_errors(result.patches.size());
#ifdef _OPENMP
#pragma omp parallel for schedule(dynamic) num_threads(thread_count) if(thread_count > 1)
#endif
    for (long long patch_index_raw = 0;
         patch_index_raw < static_cast<long long>(result.patches.size());
         ++patch_index_raw) {
      const std::size_t patch_id = static_cast<std::size_t>(patch_index_raw);
      try {
        auto& patch = result.patches[patch_id];
        if (patch.plane.valid) {
          buildLocalSurfaceRegion(patch, *cloud, *ids_by_patch[patch_id],
                                  inliers_by_patch[patch_id], options);
        }
      } catch (...) {
        surface_errors[patch_id] = std::current_exception();
      }
    }
    for (const auto& error : surface_errors) {
      if (error) std::rethrow_exception(error);
    }
  }

  // 回收验收完成后才分割原始点；未连接锚点的块仍完整保留为障碍/待定实体。
  for (std::size_t patch_id = 0; patch_id < result.patches.size(); ++patch_id) {
    const auto& patch = result.patches[patch_id];
    const auto& ids = *ids_by_patch[patch_id];
    if (!patch.plane.valid) {
      // 无法验证的局部块不能悄悄消失；保留原始点供调试窗口标红。
      for (int id : ids) {
        const auto& point = cloud->points[static_cast<std::size_t>(id)];
        result.obstacles->push_back(point);
        PointT rejected = point;
        rejected.z = std::numeric_limits<float>::quiet_NaN();
        result.relative->push_back(rejected);
      }
      continue;
    }
    std::unordered_map<int, std::uint8_t> strict_seeds;
    strict_seeds.reserve(inliers_by_patch[patch_id].size());
    for (int inlier : inliers_by_patch[patch_id]) {
      const auto& point = cloud->points[static_cast<std::size_t>(inlier)];
      if (std::fabs(point.z - patch.plane.height(point.x, point.y)) <=
          options.classification_threshold) {
        strict_seeds.emplace(inlier, 0);
      }
    }
    for (int id : ids) {
      const auto& point = cloud->points[static_cast<std::size_t>(id)];
      const int surface = patch.surfaceIndexAt(point.x, point.y);
      const bool strict_seed = strict_seeds.find(id) != strict_seeds.end();
      // 无有效细面时只保留已验证的严格粗RANSAC种子；它是实际观测点，不会
      // 将无点细格填成自由地面。其余点仍走障碍/待定链路。
      const double relative = surface >= 0
                                  ? point.z - patch.height(point.x, point.y, surface)
                                  : strict_seed
                                        ? point.z - patch.plane.height(point.x, point.y)
                                        : missingHeight;
      if (std::isfinite(relative) &&
          std::fabs(relative) <= options.classification_threshold) {
        result.ground->push_back(point);
      } else {
        result.obstacles->push_back(point);
        PointT relative_point = point;
        relative_point.z = static_cast<float>(relative);
        result.relative->push_back(relative_point);
      }
    }
  }
  return result;
}

Costmap CostmapAdapter::convert(const CloudPtr& cloud, const GroundResult& ground,
                               const PipelineOptions& options) {
  if (!std::isfinite(options.resolution) || options.resolution <= 0.0 ||
      !std::isfinite(options.ground.voxel_xy) || options.ground.voxel_xy <= 0.0 ||
      !std::isfinite(options.ground.classification_threshold) ||
      options.ground.classification_threshold <= 0.0 ||
      options.ground.classification_threshold > options.ground.inlier_threshold ||
      !std::isfinite(options.ground.support_radius) ||
      options.ground.support_radius < 0.0 ||
      !std::isfinite(options.ground.max_step) || options.ground.max_step < 0.0 ||
      !std::isfinite(options.obstacle_ground_radius) ||
      options.obstacle_ground_radius < 0.0 ||
      options.min_points_per_cell <= 0 || options.min_points_per_cell > 65535 || options.vehicle.length <= 0.0 ||
      options.vehicle.width <= 0.0 || options.vehicle.height <= 0.0 ||
      options.vehicle.headroom < 0.0 || options.vehicle.safety_margin < 0.0 ||
      options.normalize_max_cells < 1 || options.normalize_max_cells > 4 ||
      options.normalize_max_points < 1 || options.normalize_max_points > 12 ||
      !std::isfinite(options.normalize_max_depth) || options.normalize_max_depth <= 0.0 ||
      options.normalize_max_depth > 0.12 || options.normalize_min_neighbors < 5 ||
      options.normalize_min_neighbors > 8 || options.ghost_max_cells < 1 ||
      options.ghost_max_cells > 4 || options.ghost_max_points < 1 ||
      options.ghost_max_points > 12 || !std::isfinite(options.ghost_max_depth) ||
      options.ghost_max_depth <= 0.0 || options.ghost_max_depth > 0.18 ||
      options.ghost_min_neighbors < 4 || options.ghost_min_neighbors > 8 ||
      options.ghost_mean_neighbors < 5 || options.ghost_mean_neighbors > 8 ||
      options.completion_max_cells < 1 || options.completion_max_cells > 9 ||
      !std::isfinite(options.completion_max_span) || options.completion_max_span <= 0.0 ||
      options.completion_max_span > 1.0) {
    throw std::invalid_argument("代价地图参数无效");
  }

  using Clock = std::chrono::steady_clock;
  const auto classification_started = Clock::now();
  const std::size_t classification_input_points =
      (ground.ground ? ground.ground->size() : 0U) +
      (ground.obstacles ? ground.obstacles->size() : 0U);
  Costmap map;
  map.resolution = options.resolution;
  const Bounds bounds = cloudBounds(cloud);
  if (!bounds.valid) {
    makeUnknownCostmap(map);
    const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        Clock::now() - classification_started).count();
    PipelineStageRecord classification;
    classification.stage = "classification";
    classification.elapsed_ms = elapsed;
    classification.input_count = classification_input_points;
    classification.input_kind = "points";
    classification.output_count = map.region.size();
    classification.output_kind = "cells";
    classification.metrics = {{"supported_cells", 0}, {"pending_cells", 0},
                              {"occupied_cells", 0}};
    map.refinement_stages.push_back(std::move(classification));
    const auto appendEmptyRefinement = [&](const char* stage, bool skipped,
                                           const char* input_kind, const char* output_kind) {
      PipelineStageRecord record;
      record.stage = stage;
      record.skipped = skipped;
      record.input_kind = input_kind;
      record.output_kind = output_kind;
      record.metrics = {{"candidate_components", 0}, {"accepted_components", 0},
                        {"accepted_cells", 0}, {"accepted_points", 0},
                        {"rejected_size", 0}, {"rejected_support", 0},
                        {"rejected_height", 0}, {"rejected_neighbours", 0},
                        {"rejected_boundary", 0}, {"rejected_normal", 0},
                        {"rejected_clearance", 0}};
      map.refinement_stages.push_back(std::move(record));
    };
    appendEmptyRefinement("normalization", !options.enable_ground_normalization,
                          "points", "points");
    appendEmptyRefinement("ghost_removal", !options.enable_ground_ghost_removal,
                          "points", "points");
    appendEmptyRefinement("completion", !options.enable_ground_completion,
                          "cells", "cells");
    return map;
  }

  map.origin_x = bounds.min_x - map.resolution;
  map.origin_y = bounds.min_y - map.resolution;
  const double cols = std::ceil((bounds.max_x - map.origin_x) / map.resolution) + 1.0;
  const double rows = std::ceil((bounds.max_y - map.origin_y) / map.resolution) + 1.0;
  // 先检查浮点尺寸，防止极小分辨率在转换为整数时溢出并绕过范围上限。
  if (!std::isfinite(cols) || !std::isfinite(rows) || cols < 1.0 || rows < 1.0 ||
      cols * rows > 100000000.0) {
    throw std::runtime_error("代价地图范围过大，请增大分辨率");
  }
  map.cols = static_cast<int>(cols);
  map.rows = static_cast<int>(rows);
  const std::size_t count = static_cast<std::size_t>(map.rows) *
                            static_cast<std::size_t>(map.cols);

  map.region.assign(count, 5);
  map.lethal.assign(count, 1);
  map.inflated.assign(count, 0);
  map.ground_z.assign(count, missingHeight);
  map.reference_ground_z.assign(count, missingHeight);
  map.ceiling_z.assign(count, missingHeight);
  map.non_low_ceiling_z.assign(count, missingHeight);
  map.cost.assign(count, 100.0);
  map.ground_patch.assign(count, -1);
  map.ground_surface.assign(count, -1);
  map.ground_model_cell.assign(count, -1);
  map.ground_evidence.assign(count, 0);
  map.layer_mask.assign(count, layerBit(5));
  map.unclassified.assign(count, 0);
  map.occupied.assign(count, 0);
  map.low_points = makeCloud();
  map.body_points = makeCloud();
  map.high_points = makeCloud();
  map.unclassified_points = makeCloud();
  map.normalized_ground_points = makeCloud();
  map.removed_ghost_points = makeCloud();

  std::vector<std::uint8_t> supported(count, 0);
  // 每格高程来自距离最近的真实地面点的模型；绝不由无观测目标格自行补面。
  const bool external = static_cast<bool>(ground.terrain);
  if (external) {
    const auto& terrain = *ground.terrain;
    if (terrain.rows != map.rows || terrain.cols != map.cols ||
        !std::isfinite(terrain.resolution) ||
        std::fabs(terrain.resolution - map.resolution) > 1e-9 ||
        !std::isfinite(terrain.origin_x) || !std::isfinite(terrain.origin_y) ||
        std::fabs(terrain.origin_x - map.origin_x) > 1e-6 ||
        std::fabs(terrain.origin_y - map.origin_y) > 1e-6 ||
        terrain.height.size() != count || terrain.observed.size() != count) {
      throw std::invalid_argument("外部地面模型的坐标、尺寸或有效掩码与代价地图不一致");
    }
  }
  // 内部来源索引统一参与后处理，导出仍分开记录平面块和外部模型格。
  std::vector<int>& support_patch = external ? map.ground_model_cell : map.ground_patch;
  std::vector<int>& support_surface = map.ground_surface;
  std::vector<double> support_distance(count, std::numeric_limits<double>::infinity());
  const int support_cells = static_cast<int>(
      std::ceil(options.ground.support_radius / map.resolution));
  const PatchIndex patch_index = makePatchIndex(
      ground.patches, bounds, options.ground.voxel_xy);
  const auto sourceValid = [&](int source) {
    if (source < 0) return false;
    if (external) {
      return static_cast<std::size_t>(source) < count &&
             ground.terrain->observed[source] != 0 &&
             std::isfinite(ground.terrain->height[source]);
    }
    return static_cast<std::size_t>(source) < ground.patches.size() &&
           ground.patches[source].plane.valid;
  };
  const auto sourceModel = [&](int source,int surface) {
    Plane model;
    if (!sourceValid(source)) return model;
    if (!external) {
      const auto& patch = ground.patches[source];
      if (surface >= 0 && static_cast<std::size_t>(surface) < patch.local_surfaces.size() &&
          patch.local_surfaces[surface].plane.valid) return patch.local_surfaces[surface].plane;
      return patch.plane;
    }
    const auto& raster = *ground.terrain;
    const int row = source / map.cols,col = source % map.cols;
    const double height = raster.height[source];
    // 仅对原生高程场求局部差分，用于有限距离高度查询，不重新拟合地面。
    const auto gradient = [&](int dr,int dc) {
      double difference = 0.0;
      int samples = 0;
      for (int sign : {-1,1}) {
        const int rr = row + sign * dr,cc = col + sign * dc;
        if (!map.inBounds(rr,cc)) continue;
        const int other_id = map.index(rr,cc);
        const double other = raster.height[other_id];
        if (raster.observed[other_id] != 0 && std::isfinite(other) &&
            std::fabs(other-height) <= options.ground.max_step) {
          difference += (other-height) / (sign * map.resolution);
          ++samples;
        }
      }
      return samples ? difference / samples : 0.0;
    };
    double x=0.0,y=0.0;
    map.cellToWorld(row,col,x,y);
    model.a=gradient(0,1);model.b=gradient(1,0);
    model.c=height-model.a*x-model.b*y;model.valid=true;
    return model;
  };
  const auto sourcePatchAt = [&](const PointT& point) {
    if (external) {
      int row=0,col=0;map.worldToCell(point.x,point.y,row,col);
      if (!map.inBounds(row,col)) return -1;
      const int source=map.index(row,col);
      return sourceValid(source)?source:-1;
    }
    const int bx = static_cast<int>(std::floor(
        (static_cast<double>(point.x) - bounds.min_x) / options.ground.voxel_xy));
    const int by = static_cast<int>(std::floor(
        (static_cast<double>(point.y) - bounds.min_y) / options.ground.voxel_xy));
    // 常规路径直接命中。边界点或外部构造的GroundResult再检查相邻索引，
    // 仍只在常数个粗块内查找，避免对百万地面点线性扫描所有平面。
    for (const auto& offset : {std::pair<int, int>{0, 0},
                               std::pair<int, int>{-1, 0},
                               std::pair<int, int>{1, 0},
                               std::pair<int, int>{0, -1},
                               std::pair<int, int>{0, 1},
                               std::pair<int, int>{-1, -1},
                               std::pair<int, int>{-1, 1},
                               std::pair<int, int>{1, -1},
                               std::pair<int, int>{1, 1}}) {
      const auto found = patch_index.find(bucketKey(bx + offset.first, by + offset.second));
      if (found == patch_index.end()) continue;
      const auto& patch = ground.patches[found->second];
      if (point.x >= patch.x - 1e-6F && point.x <= patch.x + patch.size + 1e-6F &&
          point.y >= patch.y - 1e-6F && point.y <= patch.y + patch.size + 1e-6F) {
        return static_cast<int>(found->second);
      }
    }
    return -1;
  };
  // 建图支撑优先验证两侧已有细面的实际共享边；锚点与回收仍只看原始粗面。
  const std::vector<std::uint8_t> usable_anchor = usableAnchorPatches(
      ground.patches, patch_index, bounds, options.ground);
  std::vector<std::uint8_t> usable_patch = usableAnchorPatches(
      ground.patches, patch_index, bounds, options.ground, true);
  for (std::size_t patch_id = 0; patch_id < ground.patches.size(); ++patch_id) {
    const auto& patch = ground.patches[patch_id];
    if (!patch.plane.valid || !patch.recovered) continue;
    if (hasContinuousAnchor(patch, patch_index, ground.patches, usable_anchor,
                            bounds, options.ground)) {
      usable_patch[patch_id] = 1;
    }
  }

  if (ground.ground) {
    for (const auto& point : ground.ground->points) {
      const int source_patch = sourcePatchAt(point);
      if (!sourceValid(source_patch) ||
          (!external && !usable_patch[static_cast<std::size_t>(source_patch)])) {
        continue;
      }
      const int source_surface = external ? -1 :
          ground.patches[static_cast<std::size_t>(source_patch)].surfaceIndexAt(point.x, point.y);
      int row = 0;
      int col = 0;
      map.worldToCell(point.x, point.y, row, col);
      for (int dr = -support_cells; dr <= support_cells; ++dr) {
        for (int dc = -support_cells; dc <= support_cells; ++dc) {
          const int rr = row + dr;
          const int cc = col + dc;
          if (!map.inBounds(rr, cc)) continue;
          double x = 0.0;
          double y = 0.0;
          map.cellToWorld(rr, cc, x, y);
          const double distance = std::hypot(x - point.x, y - point.y);
          const std::size_t id = static_cast<std::size_t>(map.index(rr, cc));
          // 半径为0表示只在观测点所属栅格内提供支撑；真实点通常不落在格心，
          // 因此不能把0解释为“点与格心必须精确重合”。正半径路径保持原判定。
          if ((options.ground.support_radius == 0.0 ||
               distance <= options.ground.support_radius) &&
              distance < support_distance[id]) {
            supported[id] = 1;
            support_distance[id] = distance;
            support_patch[id] = source_patch;
            support_surface[id] = source_surface;
          }
        }
      }
    }
  }

  for (std::size_t id = 0; id < count; ++id) {
    const int patch_id = support_patch[id];
    if (!supported[id] || !sourceValid(patch_id)) {
      continue;
    }
    double x = 0.0;
    double y = 0.0;
    const int row = static_cast<int>(id / static_cast<std::size_t>(map.cols));
    const int col = static_cast<int>(id % static_cast<std::size_t>(map.cols));
    map.cellToWorld(row, col, x, y);
    // 使用源地面点所属细面（或严格粗种子）外推，不能被目标空细格替换或清除。
    map.ground_z[id] = sourceModel(patch_id,support_surface[id]).height(x,y);
    map.ground_evidence[id] = 2;
    map.reference_ground_z[id] = map.ground_z[id];
    map.ceiling_z[id] = std::numeric_limits<double>::infinity();
    map.non_low_ceiling_z[id] = std::numeric_limits<double>::infinity();
    map.region[id] = 0;
    map.lethal[id] = 0;
    map.cost[id] = 0.0;
    map.layer_mask[id] = layerBit(0);
  }

  if (ground.ground) for (const auto& point : ground.ground->points) {
    int row=0,col=0;map.worldToCell(point.x,point.y,row,col);
    if (!map.inBounds(row,col)) continue;
    const int id=map.index(row,col),source=sourcePatchAt(point);
    if (!std::isfinite(map.ground_z[id]) || !sourceValid(source) || support_patch[id]!=source) continue;
    if (external || support_surface[id]==ground.patches[source].surfaceIndexAt(point.x,point.y))
      map.ground_evidence[id]=1;
  }

  // 道路分量只由实际受支撑的地面格组成。相邻局部面只在公共边界高程连续时
  // 连通；这里不拟合、合并或平滑任何局部平面。
  std::vector<int> road_component(count, -1);
  for (std::size_t id = 0; id < count; ++id) {
    if (support_patch[id] >= 0 && std::isfinite(map.ground_z[id])) {
      road_component[id] = static_cast<int>(id);
    }
  }
  const auto findRoadRoot = [&](int id) {
    int root = id;
    while (road_component[static_cast<std::size_t>(root)] != root) {
      root = road_component[static_cast<std::size_t>(root)];
    }
    while (id != root) {
      const int parent = road_component[static_cast<std::size_t>(id)];
      road_component[static_cast<std::size_t>(id)] = root;
      id = parent;
    }
    return root;
  };
  const auto connectRoadCells = [&](int first, int second, double boundary_x,
                                   double boundary_y) {
    if (road_component[static_cast<std::size_t>(first)] < 0 ||
        road_component[static_cast<std::size_t>(second)] < 0) {
      return;
    }
    const int first_patch = support_patch[static_cast<std::size_t>(first)];
    const int second_patch = support_patch[static_cast<std::size_t>(second)];
    if (!sourceValid(first_patch) || !sourceValid(second_patch)) {
      return;
    }
    const Plane first_plane = sourceModel(first_patch,support_surface[first]);
    const Plane second_plane = sourceModel(second_patch,support_surface[second]);
    const double first_height = first_plane.height(boundary_x,boundary_y);
    const double second_height = second_plane.height(boundary_x,boundary_y);
    if (!first_plane.valid || !second_plane.valid || !std::isfinite(first_height) ||
        !std::isfinite(second_height) ||
        std::fabs(first_height - second_height) > options.ground.max_step) {
      return;
    }
    const int first_root = findRoadRoot(first);
    const int second_root = findRoadRoot(second);
    if (first_root != second_root) {
      road_component[static_cast<std::size_t>(second_root)] = first_root;
    }
  };
  for (int row = 0; row < map.rows; ++row) {
    for (int col = 0; col < map.cols; ++col) {
      const int id = map.index(row, col);
      if (col + 1 < map.cols) {
        const double boundary_x = map.origin_x + (col + 1) * map.resolution;
        const double boundary_y = map.origin_y + (row + .5) * map.resolution;
        connectRoadCells(id, map.index(row, col + 1), boundary_x, boundary_y);
      }
      if (row + 1 < map.rows) {
        const double boundary_x = map.origin_x + (col + .5) * map.resolution;
        const double boundary_y = map.origin_y + (row + 1) * map.resolution;
        connectRoadCells(id, map.index(row + 1, col), boundary_x, boundary_y);
      }
    }
  }
  for (std::size_t id = 0; id < count; ++id) {
    if (road_component[id] >= 0) road_component[id] = findRoadRoot(static_cast<int>(id));
  }

  const int minimum_points = std::max(1, options.min_points_per_cell);
  std::vector<std::uint16_t> low(count, 0);
  std::vector<std::uint16_t> body(count, 0);
  std::vector<std::uint16_t> high(count, 0);
  const auto add = [minimum_points](std::uint16_t& value) {
    if (value < static_cast<std::uint16_t>(std::min(minimum_points, 65535))) {
      ++value;
    }
  };
  const double low_height = 0.30;
  const double clearance = options.vehicle.lethalHeight();
  const double reference_padding = .5 * std::hypot(map.resolution, map.resolution);
  const auto localPatchAt = [&](const PointT& point) {
    if (external) return sourcePatchAt(point);
    const int bx = static_cast<int>(std::floor(
        (static_cast<double>(point.x) - bounds.min_x) / options.ground.voxel_xy));
    const int by = static_cast<int>(std::floor(
        (static_cast<double>(point.y) - bounds.min_y) / options.ground.voxel_xy));
    const auto found = patch_index.find(bucketKey(bx, by));
    if (found == patch_index.end() || !usable_patch[found->second]) return -1;
    return static_cast<int>(found->second);
  };
  struct ReferenceCandidate {
    int component = -1;
    int patch = -1;
    int support = -1;
    int surface = -1;
    double distance = std::numeric_limits<double>::infinity();
  };
  struct ReferenceChoice {
    bool has_candidate = false;
    bool valid = false;
    bool needs_point_check = false;
    int patch = -1;
    int support = -1;
    int surface = -1;
    double distance = std::numeric_limits<double>::infinity();
  };
  std::unordered_map<BucketKey, ReferenceChoice> reference_cache;
  reference_cache.reserve(std::min<std::size_t>(count / 16U + 1U, 1048576U));
  const auto referenceCacheKey = [](int id, int local_patch) {
    return (static_cast<BucketKey>(static_cast<std::uint32_t>(id)) << 32U) |
           static_cast<std::uint32_t>(local_patch + 1);
  };
  const auto selectReference = [&](double query_x, double query_y, int row, int col,
                                   double radius) {
    ReferenceChoice choice;
    const int cells = static_cast<int>(std::ceil(radius / map.resolution));
    std::vector<ReferenceCandidate> candidates;
    for (int dr = -cells; dr <= cells; ++dr) {
      for (int dc = -cells; dc <= cells; ++dc) {
        const int rr = row + dr;
        const int cc = col + dc;
        if (!map.inBounds(rr, cc)) continue;
        const int support = map.index(rr, cc);
        const int component = road_component[static_cast<std::size_t>(support)];
        const int patch = support_patch[static_cast<std::size_t>(support)];
        const int surface_id = support_surface[static_cast<std::size_t>(support)];
        if (component < 0 || !sourceValid(patch)) {
          continue;
        }
        double support_x = 0.0;
        double support_y = 0.0;
        map.cellToWorld(rr, cc, support_x, support_y);
        const double candidate_distance = std::hypot(support_x - query_x, support_y - query_y);
        if (candidate_distance > radius) continue;
        const Plane surface = sourceModel(patch,surface_id);
        const double candidate_height = surface.height(query_x,query_y);
        if (!surface.valid ||
            !std::isfinite(candidate_height)) continue;
        auto found = std::find_if(candidates.begin(), candidates.end(),
                                  [component](const ReferenceCandidate& candidate) {
                                    return candidate.component == component;
                                  });
        if (found == candidates.end()) {
          candidates.push_back({component, patch, support, surface_id, candidate_distance});
        } else if (candidate_distance < found->distance) {
          *found = {component, patch, support, surface_id, candidate_distance};
        }
      }
    }
    if (candidates.empty()) return choice;
    choice.has_candidate = true;
    const auto best = std::min_element(candidates.begin(), candidates.end(),
                                       [](const ReferenceCandidate& left,
                                          const ReferenceCandidate& right) {
                                         return left.distance < right.distance;
                                       });
    const Plane best_plane = sourceModel(best->patch,best->surface);
    const double best_height = best_plane.height(query_x,query_y);
    const double tie_distance = std::max(map.resolution, 1e-6);
    const double cache_distance_uncertainty = std::hypot(map.resolution, map.resolution);
    for (const auto& candidate : candidates) {
      if (candidate.component == best->component) continue;
      if (candidate.distance <= best->distance + tie_distance +
                                    cache_distance_uncertainty) {
        // 格心到任意点最多相差半格对角线；近边界格按真实点位复核。
        choice.needs_point_check = true;
      }
      if (candidate.distance > best->distance + tie_distance) continue;
      const double height = sourceModel(candidate.patch,candidate.surface).height(query_x,query_y);
      if (!std::isfinite(height) || !std::isfinite(best_height) ||
          std::fabs(height - best_height) > options.ground.max_step) {
        return choice;
      }
    }
    choice.valid = std::isfinite(best_height);
    choice.patch = best->patch;
    choice.support = best->support;
    choice.surface = best->surface;
    choice.distance = best->distance;
    return choice;
  };
  const auto findReferenceGround = [&](const PointT& point, int row, int col,
                                        double& reference, double& distance) {
    const int local_patch = localPatchAt(point);
    const int id = map.index(row, col);
    const int direct_patch = support_patch[static_cast<std::size_t>(id)];
    if (local_patch >= 0 && direct_patch == local_patch &&
        std::isfinite(map.ground_z[static_cast<std::size_t>(id)])) {
      const Plane plane = sourceModel(direct_patch,support_surface[id]);
      reference = plane.height(point.x,point.y);
      distance = 0.0;
      return plane.valid && std::isfinite(reference);
    }
    const BucketKey key = referenceCacheKey(id, local_patch);
    auto cached = reference_cache.find(key);
    if (cached == reference_cache.end()) {
      double center_x = 0.0;
      double center_y = 0.0;
      map.cellToWorld(row, col, center_x, center_y);
      cached = reference_cache.emplace(
          key, selectReference(center_x, center_y, row, col,
                               options.obstacle_ground_radius + reference_padding)).first;
    }
    ReferenceChoice choice = cached->second;
    if (!choice.has_candidate) return false;
    if (!choice.valid || choice.needs_point_check) {
      // 格心恰在双道路边界时，按真实点位复核，避免缓存把一整格误判为歧义。
      choice = selectReference(point.x, point.y, row, col, options.obstacle_ground_radius);
    } else {
      double support_x = 0.0;
      double support_y = 0.0;
      const int support_row = choice.support / map.cols;
      const int support_col = choice.support % map.cols;
      map.cellToWorld(support_row, support_col, support_x, support_y);
      const double exact_distance = std::hypot(support_x - point.x, support_y - point.y);
      if (exact_distance > options.obstacle_ground_radius) {
        // 格心的扩展半径只用于缓存；真实障碍点始终严格受公开半径限制。
        choice = selectReference(point.x, point.y, row, col, options.obstacle_ground_radius);
      } else {
        choice.distance = exact_distance;
      }
    }
    if (!choice.valid || !sourceValid(choice.patch)) {
      return false;
    }
    const Plane plane = sourceModel(choice.patch,choice.surface);
    reference = plane.height(point.x,point.y);
    distance = choice.distance;
    return plane.valid && std::isfinite(reference) &&
           distance <= options.obstacle_ground_radius;
  };

  enum class ObstacleBand { outside, residual, pending, low, body, high };
  struct PendingObservation {
    PointT point;
    // 必须按该格实际地面来源在点位重新求高程，不能拿格心或墙体参考代替。
    double relative = missingHeight;
  };
  std::unordered_map<int, std::vector<PendingObservation>> pending_by_cell;
  // 只记录去噪后仍存在、已由现有道路参考认定贴地、但尚无支撑的真实点。
  std::unordered_map<int, std::vector<PointT>> residual_by_cell;
  pending_by_cell.reserve(std::min<std::size_t>(count / 32U + 1U, 1048576U));
  std::vector<double> reference_distance(count,
                                         std::numeric_limits<double>::infinity());
  for (std::size_t id = 0; id < count; ++id) {
    if (std::isfinite(map.ground_z[id])) reference_distance[id] = 0.0;
  }
  const auto classifyObstacle = [&](const PointT& point, int& id,
                                    double& reference, double& distance) {
    int row = 0;
    int col = 0;
    map.worldToCell(point.x, point.y, row, col);
    if (!map.inBounds(row, col)) return ObstacleBand::outside;
    id = map.index(row, col);
    reference = missingHeight;
    distance = std::numeric_limits<double>::infinity();
    if (!findReferenceGround(point, row, col, reference, distance)) {
      return ObstacleBand::pending;
    }
    const double relative_height = point.z - reference;
    if (!std::isfinite(relative_height)) return ObstacleBand::pending;
    // 只有紧贴可信局部面的残差才回归地面，不构成已观测实体。
    if (std::fabs(relative_height) <= options.ground.classification_threshold) {
      return ObstacleBand::residual;
    }
    if (relative_height < 0.0) return ObstacleBand::pending;
    if (relative_height < low_height) return ObstacleBand::low;
    if (relative_height <= clearance) return ObstacleBand::body;
    return ObstacleBand::high;
  };
  const auto markPending = [&](int id, const PointT& point) {
    const std::size_t index = static_cast<std::size_t>(id);
    double relative = missingHeight;
    const int patch_id = support_patch[index];
    const int surface_id = support_surface[index];
    if (sourceValid(patch_id)) {
      const Plane model = sourceModel(patch_id,surface_id);
      const double ground_height = model.height(point.x,point.y);
      if (model.valid && std::isfinite(ground_height)) {
        relative = point.z - ground_height;
      }
    }
    pending_by_cell[id].push_back({point, relative});
    map.occupied[index] = 1;
    map.unclassified[index] = 1;
  };
  if (ground.obstacles) {
    for (const auto& point : ground.obstacles->points) {
      int id = -1;
      double reference = missingHeight;
      double distance = std::numeric_limits<double>::infinity();
      const ObstacleBand band = classifyObstacle(point, id, reference, distance);
      if (band == ObstacleBand::outside) continue;
      if (std::isfinite(reference) &&
          distance < reference_distance[static_cast<std::size_t>(id)]) {
        map.reference_ground_z[static_cast<std::size_t>(id)] = reference;
        reference_distance[static_cast<std::size_t>(id)] = distance;
      }
      if (band == ObstacleBand::residual) {
        if (options.enable_ground_completion && !std::isfinite(map.ground_z[id])) {
          residual_by_cell[id].push_back(point);
        }
        continue;
      }
      if (band == ObstacleBand::pending) {
        markPending(id, point);
        continue;
      }
      map.occupied[static_cast<std::size_t>(id)] = 1;
      if (band == ObstacleBand::low) {
        add(low[static_cast<std::size_t>(id)]);
      } else if (band == ObstacleBand::body) {
        add(body[static_cast<std::size_t>(id)]);
      } else {
        add(high[static_cast<std::size_t>(id)]);
      }
    }
  }

  for (std::size_t id = 0; id < count; ++id) {
    if (low[id] >= minimum_points) map.layer_mask[id] |= layerBit(2);
    if (body[id] >= minimum_points) map.layer_mask[id] |= layerBit(1);
    if (high[id] >= minimum_points) map.layer_mask[id] |= layerBit(3);
  }

  if (ground.obstacles) {
    for (const auto& point : ground.obstacles->points) {
      int id = -1;
      double reference = missingHeight;
      double distance = std::numeric_limits<double>::infinity();
      const ObstacleBand band = classifyObstacle(point, id, reference, distance);
      if (band == ObstacleBand::outside || band == ObstacleBand::residual ||
          band == ObstacleBand::pending) {
        continue;
      }
      const std::size_t index = static_cast<std::size_t>(id);
      const bool accepted =
          (band == ObstacleBand::low && low[index] >= minimum_points) ||
          (band == ObstacleBand::body && body[index] >= minimum_points) ||
          (band == ObstacleBand::high && high[index] >= minimum_points);
      if (!accepted) {
        markPending(id, point);
      } else {
        double& ceiling = map.ceiling_z[index];
        if (!std::isfinite(ceiling) || point.z < ceiling) ceiling = point.z;
        if (band != ObstacleBand::low) {
          double& non_low_ceiling = map.non_low_ceiling_z[index];
          if (!std::isfinite(non_low_ceiling) || point.z < non_low_ceiling) {
            non_low_ceiling = point.z;
          }
        }
        if (band == ObstacleBand::low) {
          map.low_points->push_back(point);
        } else if (band == ObstacleBand::body) {
          map.body_points->push_back(point);
        } else {
          map.high_points->push_back(point);
        }
      }
    }
  }

  for (std::size_t id = 0; id < count; ++id) {
    if (map.occupied[id] != 0) map.layer_mask[id] &= static_cast<std::uint8_t>(~layerBit(5));
    if (map.unclassified[id] != 0) map.layer_mask[id] |= layerBit(7);
  }

  if (options.enable_terrain_limits) {
    for (int row = 0; row < map.rows; ++row) {
      for (int col = 0; col < map.cols; ++col) {
        const int id = map.index(row, col);
        const double z = map.ground_z[static_cast<std::size_t>(id)];
        if (!std::isfinite(z)) continue;
        for (const auto& offset : {std::pair<int, int>{0, 1},
                                   std::pair<int, int>{1, 0}}) {
          const int rr = row + offset.first;
          const int cc = col + offset.second;
          if (!map.inBounds(rr, cc)) continue;
          const int other = map.index(rr, cc);
          const double other_z = map.ground_z[static_cast<std::size_t>(other)];
          if (std::isfinite(other_z) &&
              std::fabs(z - other_z) > options.ground.max_step) {
            map.layer_mask[static_cast<std::size_t>(id)] |= layerBit(6);
            map.layer_mask[static_cast<std::size_t>(other)] |= layerBit(6);
          }
        }
      }
    }
  }

  // 仅规范已有真实地面支撑格上的少量近地待定观测。这里不拟合新面、不改
  // ground_z/来源、不向相邻无支撑格传播；待定格先按完整连通分量审核，避免
  // 从大面积灰区中挑出少量点绕过保守判定。
  const double normalize_depth = std::min(options.ground.inlier_threshold,
                                          options.normalize_max_depth);
  const double ghost_depth = std::min({options.ground.max_step,
                                       options.ground.inlier_threshold +
                                           options.ground.classification_threshold,
                                       options.ghost_max_depth});
  struct RefinementStats {
    std::size_t candidate_components = 0, accepted_components = 0;
    std::size_t accepted_cells = 0, accepted_points = 0;
    std::size_t rejected_size = 0, rejected_support = 0, rejected_height = 0;
    std::size_t rejected_neighbours = 0, rejected_boundary = 0;
    std::size_t rejected_normal = 0, rejected_clearance = 0;
    void reject(const std::string& reason) {
      if (reason == "size") ++rejected_size;
      else if (reason == "support") ++rejected_support;
      else if (reason == "height") ++rejected_height;
      else if (reason == "neighbours") ++rejected_neighbours;
      else if (reason == "boundary") ++rejected_boundary;
      else if (reason == "normal") ++rejected_normal;
      else if (reason == "clearance") ++rejected_clearance;
    }
    std::vector<std::pair<std::string, std::size_t>> metrics() const {
      return {{"candidate_components", candidate_components},
              {"accepted_components", accepted_components},
              {"accepted_cells", accepted_cells}, {"accepted_points", accepted_points},
              {"rejected_size", rejected_size}, {"rejected_support", rejected_support},
              {"rejected_height", rejected_height}, {"rejected_neighbours", rejected_neighbours},
              {"rejected_boundary", rejected_boundary}, {"rejected_normal", rejected_normal},
              {"rejected_clearance", rejected_clearance}};
    }
  };
  RefinementStats normalization_stats, ghost_stats, completion_stats;
  std::size_t normalization_input_points = 0, ghost_input_points = 0;
  std::size_t completion_input_cells = 0;
  Clock::duration normalization_elapsed{}, ghost_elapsed{}, completion_elapsed{};
  std::int64_t classification_elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
      Clock::now() - classification_started).count();
  const std::size_t classified_supported_cells = static_cast<std::size_t>(std::count_if(
      map.ground_z.begin(), map.ground_z.end(), [](double z) { return std::isfinite(z); }));
  const std::size_t classified_pending_cells = static_cast<std::size_t>(std::count(
      map.unclassified.begin(), map.unclassified.end(), std::uint8_t{1}));
  const std::size_t classified_occupied_cells = static_cast<std::size_t>(std::count(
      map.occupied.begin(), map.occupied.end(), std::uint8_t{1}));
  std::unordered_set<int> visited_pending;
  std::unordered_set<int> normalized_cells;
  std::unordered_set<int> removed_ghost_cells;
  visited_pending.reserve(pending_by_cell.size());
  normalized_cells.reserve(pending_by_cell.size());
  removed_ghost_cells.reserve(pending_by_cell.size());
  const auto reliableRoadNeighbourCount = [&](int id, int component_id) {
    const int row = id / map.cols;
    const int col = id % map.cols;
    int reliable = 0;
    for (int dr = -1; dr <= 1; ++dr) {
      for (int dc = -1; dc <= 1; ++dc) {
        if (dr == 0 && dc == 0) continue;
        const int rr = row + dr;
        const int cc = col + dc;
        if (!map.inBounds(rr, cc)) continue;
        const std::size_t neighbour = static_cast<std::size_t>(map.index(rr, cc));
        if (map.unclassified[neighbour] != 0 || !std::isfinite(map.ground_z[neighbour]) ||
            !sourceValid(support_patch[neighbour]) || road_component[neighbour] != component_id ||
            low[neighbour] != 0 || body[neighbour] != 0 ||
            (map.layer_mask[neighbour] & layerBit(6)) != 0) {
          continue;
        }
        ++reliable;
      }
    }
    return reliable;
  };
  const auto refinement_loop_started = Clock::now();
  for (const auto& entry : pending_by_cell) {
    const int start = entry.first;
    if (visited_pending.find(start) != visited_pending.end()) continue;
    const auto shared_started = Clock::now();
    std::vector<int> component_cells;
    std::vector<int> queue{start};
    visited_pending.emplace(start);
    for (std::size_t head = 0; head < queue.size(); ++head) {
      const int current = queue[head];
      component_cells.push_back(current);
      const int row = current / map.cols;
      const int col = current % map.cols;
      for (int dr = -1; dr <= 1; ++dr) {
        for (int dc = -1; dc <= 1; ++dc) {
          if (dr == 0 && dc == 0) continue;
          const int rr = row + dr;
          const int cc = col + dc;
          if (!map.inBounds(rr, cc)) continue;
          const int next = map.index(rr, cc);
          if (pending_by_cell.find(next) == pending_by_cell.end() ||
              !visited_pending.emplace(next).second) {
            continue;
          }
          queue.push_back(next);
        }
      }
    }

    bool normalize = options.enable_ground_normalization &&
                     component_cells.size() <= static_cast<std::size_t>(options.normalize_max_cells);
    std::string normalize_rejection;
    if (options.enable_ground_normalization) {
      ++normalization_stats.candidate_components;
      if (component_cells.size() > static_cast<std::size_t>(options.normalize_max_cells)) {
        normalize_rejection = "size";
      }
    }
    std::size_t point_count = 0;
    int road_id = -1;
    for (int id : component_cells) {
      const std::size_t index = static_cast<std::size_t>(id);
      const auto observations = pending_by_cell.find(id);
      point_count += observations->second.size();
      if (!std::isfinite(map.ground_z[index]) || !sourceValid(support_patch[index]) ||
          low[index] != 0 || body[index] != 0 || road_component[index] < 0) {
        normalize = false;
        if (options.enable_ground_normalization && normalize_rejection.empty()) {
          normalize_rejection = "support";
        }
        continue;
      }
      if (road_id < 0) {
        road_id = road_component[index];
      } else if (road_id != road_component[index]) {
        normalize = false;
        if (options.enable_ground_normalization && normalize_rejection.empty()) {
          normalize_rejection = "support";
        }
      }
      if (options.enable_ground_normalization) {
        for (const auto& observation : observations->second) {
          if (!std::isfinite(observation.relative) ||
              observation.relative < -normalize_depth ||
              observation.relative >= -options.ground.classification_threshold) {
            normalize = false;
            if (normalize_rejection.empty()) normalize_rejection = "height";
            break;
          }
        }
      }
    }
    normalization_input_points += options.enable_ground_normalization ? point_count : 0;
    if (options.enable_ground_normalization && point_count >
            static_cast<std::size_t>(options.normalize_max_points) &&
        normalize_rejection.empty()) {
      normalize_rejection = "size";
    }
    if (point_count > static_cast<std::size_t>(options.normalize_max_points)) normalize = false;
    if (road_id < 0) {
      normalize = false;
      if (options.enable_ground_normalization && normalize_rejection.empty()) {
        normalize_rejection = "support";
      }
    }
    if (normalize) {
      for (int id : component_cells) {
        if (reliableRoadNeighbourCount(id, road_id) < options.normalize_min_neighbors) {
          normalize = false;
          if (normalize_rejection.empty()) normalize_rejection = "neighbours";
          break;
        }
      }
    }
    if (options.enable_ground_normalization) {
      normalization_elapsed += Clock::now() - shared_started;
      if (normalize) {
        ++normalization_stats.accepted_components;
        normalization_stats.accepted_cells += component_cells.size();
        normalization_stats.accepted_points += point_count;
      } else {
        normalization_stats.reject(normalize_rejection.empty() ? "support" : normalize_rejection);
      }
    }
    if (normalize) {
      normalized_cells.insert(component_cells.begin(), component_cells.end());
      continue;
    }
    if (!options.enable_ground_ghost_removal) continue;

    // 归一失败后才检查残影；共享的连通分量扫描只记入归一阶段，避免两阶段重复计时。
    if (!options.enable_ground_normalization) {
      ghost_elapsed += Clock::now() - shared_started;
    }
    const auto ghost_started = Clock::now();
    ghost_input_points += point_count;
    ++ghost_stats.candidate_components;
    bool remove_ghost = component_cells.size() <=
                            static_cast<std::size_t>(options.ghost_max_cells) &&
                        point_count <= static_cast<std::size_t>(options.ghost_max_points) &&
                        road_id >= 0;
    std::string ghost_rejection;
    if (component_cells.size() > static_cast<std::size_t>(options.ghost_max_cells) ||
        point_count > static_cast<std::size_t>(options.ghost_max_points)) {
      ghost_rejection = "size";
    } else if (road_id < 0) {
      ghost_rejection = "support";
    }
    int reliable_sum = 0;
    for (int id : component_cells) {
      const std::size_t index = static_cast<std::size_t>(id);
      const auto observations = pending_by_cell.find(id);
      if (!std::isfinite(map.ground_z[index]) || !sourceValid(support_patch[index]) ||
          low[index] != 0 || body[index] != 0 ||
          (map.layer_mask[index] & layerBit(6)) != 0 ||
          road_component[index] != road_id) {
        remove_ghost = false;
        if (ghost_rejection.empty()) ghost_rejection = "support";
        break;
      }
      for (const auto& observation : observations->second) {
        if (!std::isfinite(observation.relative) || observation.relative >= 0.0 ||
            -observation.relative > ghost_depth) {
          remove_ghost = false;
          if (ghost_rejection.empty()) ghost_rejection = "height";
          break;
        }
      }
      if (!remove_ghost) break;
      const int reliable = reliableRoadNeighbourCount(id, road_id);
      if (reliable < options.ghost_min_neighbors) {
        remove_ghost = false;
        if (ghost_rejection.empty()) ghost_rejection = "neighbours";
        break;
      }
      reliable_sum += reliable;
    }
    if (remove_ghost && reliable_sum < options.ghost_mean_neighbors *
                                           static_cast<int>(component_cells.size())) {
      remove_ghost = false;
      if (ghost_rejection.empty()) ghost_rejection = "neighbours";
    }
    ghost_elapsed += Clock::now() - ghost_started;
    if (remove_ghost) {
      removed_ghost_cells.insert(component_cells.begin(), component_cells.end());
      ++ghost_stats.accepted_components;
      ghost_stats.accepted_cells += component_cells.size();
      ghost_stats.accepted_points += point_count;
    } else {
      ghost_stats.reject(ghost_rejection.empty() ? "support" : ghost_rejection);
    }
  }
  if (!options.enable_ground_normalization && !options.enable_ground_ghost_removal) {
    classification_elapsed_ms += std::chrono::duration_cast<std::chrono::milliseconds>(
        Clock::now() - refinement_loop_started).count();
  }
  auto normalization_apply_started = Clock::now();
  for (int id : normalized_cells) {
    const std::size_t index = static_cast<std::size_t>(id);
    // low/body 已在审核阶段否决；高空实体可以和同XY的近地观测共存。
    map.unclassified[index] = 0;
    map.occupied[index] = high[index] != 0 ? 1 : 0;
    map.layer_mask[index] &= static_cast<std::uint8_t>(~layerBit(7));
  }
  if (options.enable_ground_normalization) {
    normalization_elapsed += Clock::now() - normalization_apply_started;
  }
  const auto ghost_apply_started = Clock::now();
  for (int id : removed_ghost_cells) {
    const std::size_t index = static_cast<std::size_t>(id);
    // 残影没有改变地面来源；高空实体仍按原有层保留占据和可视化。
    map.unclassified[index] = 0;
    map.occupied[index] = high[index] != 0 ? 1 : 0;
    map.layer_mask[index] &= static_cast<std::uint8_t>(~layerBit(7));
  }
  if (options.enable_ground_ghost_removal) {
    ghost_elapsed += Clock::now() - ghost_apply_started;
  }
  const auto classification_partition_started = Clock::now();
  for (const auto& entry : pending_by_cell) {
    const bool normalized = normalized_cells.find(entry.first) != normalized_cells.end();
    const bool removed_ghost = removed_ghost_cells.find(entry.first) !=
                               removed_ghost_cells.end();
    for (const auto& observation : entry.second) {
      if (normalized) {
        map.normalized_ground_points->push_back(observation.point);
      } else if (removed_ghost) {
        map.removed_ghost_points->push_back(observation.point);
      } else {
        map.unclassified_points->push_back(observation.point);
      }
    }
  }
  classification_elapsed_ms += std::chrono::duration_cast<std::chrono::milliseconds>(
      Clock::now() - classification_partition_started).count();

  const auto final_classification_started = Clock::now();
  for (std::size_t id = 0; id < count; ++id) {
    const std::uint8_t layers = map.layer_mask[id];
    const bool known_ground = std::isfinite(map.ground_z[id]);
    const bool pending = (layers & layerBit(7)) != 0;
    const bool trusted_ground = known_ground && !pending;
    const bool terrain = (layers & layerBit(6)) != 0;
    if (layers & layerBit(1)) {
      map.region[id] = 1;
      map.lethal[id] = 1;
      map.cost[id] = 100.0;
    } else if (layers & layerBit(2)) {
      map.region[id] = 2;
      map.lethal[id] = 1;
      map.cost[id] = 100.0;
    } else if (pending) {
      map.region[id] = 7;
      map.lethal[id] = 1;
      map.cost[id] = 100.0;
    } else if (layers & layerBit(3)) {
      map.region[id] = 3;
      map.lethal[id] = terrain || !trusted_ground;
      map.cost[id] = map.lethal[id] ? 100.0 : 15.0;
    } else if (terrain) {
      map.region[id] = 6;
      map.lethal[id] = 1;
      map.cost[id] = 100.0;
    } else if (trusted_ground) {
      map.region[id] = 0;
      map.lethal[id] = 0;
      map.cost[id] = 0.0;
    } else {
      map.region[id] = 5;
      map.lethal[id] = 1;
      map.cost[id] = 100.0;
    }
    // bit0 只表达经过验证且可通行的地面；致命、未知或地形限制不能同时伪装为自由层。
    if (map.lethal[id] != 0) map.layer_mask[id] &= static_cast<std::uint8_t>(~layerBit(0));
  }
  classification_elapsed_ms += std::chrono::duration_cast<std::chrono::milliseconds>(
      Clock::now() - final_classification_started).count();

  const auto completion_started = Clock::now();
  if (options.enable_ground_completion) {
    // 冻结原图后整块审核：8邻域外连未知、大孔、实体接触区都不补。
    // 回收真实点与纯孔洞推断共用此掩码，任何补出格都不会成为新的道路证据。
    const auto pureUnknown = [&](int id) {
      return map.region[id] == 5 && map.layer_mask[id] == layerBit(5) &&
             map.occupied[id] == 0 && map.unclassified[id] == 0 &&
             std::isnan(map.ground_z[id]) && std::isnan(map.ceiling_z[id]);
    };
    const auto reliableBoundary = [&](int id) {
      return map.region[id] == 0 && map.lethal[id] == 0 && map.occupied[id] == 0 &&
             map.unclassified[id] == 0 && std::isfinite(map.ground_z[id]) &&
             sourceValid(support_patch[id]) && road_component[id] >= 0 &&
             !std::isnan(map.ceiling_z[id]);
    };
    const auto sourcePlane = [&](int id) {
      return sourceModel(support_patch[id], support_surface[id]);
    };
    struct ProposedCompletion {
      GroundCompletion evidence;
      double ground = missingHeight,ceiling = missingHeight;
    };
    std::vector<ProposedCompletion> proposed;
    std::vector<std::uint8_t> visited(count, 0);
    for (std::size_t start = 0; start < count; ++start) {
      if (visited[start] || !pureUnknown(static_cast<int>(start))) continue;
      std::vector<int> cells{static_cast<int>(start)};
      visited[start] = 1;
      bool touches_edge = false;
      int min_row = map.rows,max_row = -1,min_col = map.cols,max_col = -1;
      for (std::size_t head = 0; head < cells.size(); ++head) {
        const int row = cells[head] / map.cols,col = cells[head] % map.cols;
        min_row = std::min(min_row,row);max_row = std::max(max_row,row);
        min_col = std::min(min_col,col);max_col = std::max(max_col,col);
        if (row == 0 || col == 0 || row + 1 == map.rows || col + 1 == map.cols) touches_edge = true;
        for (int dr = -1; dr <= 1; ++dr) for (int dc = -1; dc <= 1; ++dc) {
          const int rr = row + dr,cc = col + dc;
          if (!map.inBounds(rr,cc)) continue;
          const int next = map.index(rr,cc);
          if (visited[next] || !pureUnknown(next)) continue;
          visited[next] = 1;
          cells.push_back(next);
        }
      }
      ++completion_stats.candidate_components;
      completion_input_cells += cells.size();
      if (touches_edge) {
        completion_stats.reject("boundary");
        continue;
      }
      if (cells.size() > static_cast<std::size_t>(options.completion_max_cells) ||
          (max_row - min_row + 1) * map.resolution > options.completion_max_span + 1e-9 ||
          (max_col - min_col + 1) * map.resolution > options.completion_max_span + 1e-9) {
        completion_stats.reject("size");
        continue;
      }
      std::vector<int> boundary;
      bool valid = true;
      std::string rejection;
      int component = -1;
      double ceiling = std::numeric_limits<double>::infinity();
      for (int id : cells) {
        const int row = id / map.cols,col = id % map.cols;
        for (int dr = -1; dr <= 1; ++dr) for (int dc = -1; dc <= 1; ++dc) {
          const int other = map.index(row + dr,col + dc);
          if (std::find(cells.begin(),cells.end(),other) != cells.end()) continue;
          if (!reliableBoundary(other) ||
              (component >= 0 && road_component[other] != component)) {
            valid = false;
            if (rejection.empty()) rejection = "boundary";
            continue;
          }
          component = road_component[other];
          ceiling = std::min(ceiling,map.ceiling_z[other]);
          if (std::find(boundary.begin(),boundary.end(),other) == boundary.end()) boundary.push_back(other);
        }
      }
      if (!valid || boundary.empty()) {
        completion_stats.reject(rejection.empty() ? "boundary" : rejection);
        continue;
      }
      for (int first : boundary) for (int second : boundary) {
        if (!sourcePlane(first).valid ||
            planeNormalDot(sourcePlane(first),sourcePlane(second)) < options.ground.min_normal_z) {
          valid = false;
          if (rejection.empty()) rejection = "normal";
        }
      }
      if (!valid) {
        completion_stats.reject(rejection.empty() ? "normal" : rejection);
        continue;
      }
      // 所有局部面在同一XY位置投影后才比较残差，坡面自身的高程变化不会被当作台阶。
      const auto predict = [&](double x,double y,double& height,double& error,double& distance) {
        double weighted = 0.0,weights = 0.0;
        distance = 0.0;
        for (int source : boundary) {
          double sx = 0.0,sy = 0.0;
          map.cellToWorld(source / map.cols,source % map.cols,sx,sy);
          const double d = std::hypot(x - sx,y - sy);
          const double weight = 1.0 / std::max(d * d,map.resolution * map.resolution * 0.25);
          const double prediction = sourcePlane(source).height(x,y);
          if (!std::isfinite(prediction)) return false;
          weighted += weight * prediction;weights += weight;
          distance = std::max(distance,d);
        }
        height = weighted / weights;
        error = 0.0;
        for (int source : boundary) error = std::max(error,std::fabs(sourcePlane(source).height(x,y) - height));
        return std::isfinite(height) && error <= options.ground.classification_threshold;
      };
      struct RecoveredPoint { PointT point; int patch,surface; };
      std::vector<RecoveredPoint> recovered;
      for (int id : cells) {
        const auto found = residual_by_cell.find(id);
        if (found == residual_by_cell.end()) continue;
        for (const auto& point : found->second) {
          double prediction = 0.0,error = 0.0,distance = 0.0;
          if (!predict(point.x,point.y,prediction,error,distance)) {
            valid = false;
            if (rejection.empty()) rejection = "height";
            break;
          }
          bool matches = true;
          for (int source : boundary) {
            if (std::fabs(point.z - sourcePlane(source).height(point.x,point.y)) >
                options.ground.classification_threshold) matches = false;
          }
          if (!matches) {
            valid = false;
            if (rejection.empty()) rejection = "height";
            break;
          }
          // 沿用现有参考选择的道路冲突判定，且来源必须真的位于已审核的孔洞边界。
          const auto choice = selectReference(point.x,point.y,id / map.cols,id % map.cols,
                                               options.obstacle_ground_radius);
          if (!choice.valid || std::find(boundary.begin(),boundary.end(),choice.support) == boundary.end() ||
              road_component[choice.support] != component) {
            valid = false;
            if (rejection.empty()) rejection = "support";
            break;
          }
          recovered.push_back({point,choice.patch,choice.surface});
        }
        if (!valid) break;
      }
      if (!valid) {
        completion_stats.reject(rejection.empty() ? "support" : rejection);
        continue;
      }
      std::vector<ProposedCompletion> local;
      for (int id : cells) {
        double x = 0.0,y = 0.0;
        map.cellToWorld(id / map.cols,id % map.cols,x,y);
        ProposedCompletion candidate;
        auto& evidence = candidate.evidence;
        evidence.index = id;evidence.kind = 2;evidence.source_cells = boundary;
        if (!predict(x,y,candidate.ground,evidence.max_prediction_error,evidence.max_support_distance)) {
          valid = false;
          if (rejection.empty()) rejection = "height";
          break;
        }
        const RecoveredPoint* nearest = nullptr;
        double nearest_distance = std::numeric_limits<double>::infinity();
        for (const auto& point : recovered) {
          const double d = std::hypot(x - point.point.x,y - point.point.y);
          bool same_cell = false;
          if (options.ground.support_radius == 0.0) {
            int point_row=0,point_col=0;
            map.worldToCell(point.point.x,point.point.y,point_row,point_col);
            same_cell = map.inBounds(point_row,point_col) && map.index(point_row,point_col)==id;
          }
          if ((same_cell || d <= options.ground.support_radius) && d < nearest_distance) {
            nearest = &point;nearest_distance = d;
          }
        }
        if (nearest) {
          const double height = sourceModel(nearest->patch,nearest->surface).height(x,y);
          double error = 0.0;
          for (int source : boundary) error = std::max(error,std::fabs(sourcePlane(source).height(x,y) - height));
          if (std::isfinite(height) && error <= options.ground.classification_threshold) {
            candidate.ground = height;evidence.kind = 1;
            evidence.observed_point = {nearest->point.x,nearest->point.y,nearest->point.z};
            evidence.source_patch = external ? -1 : nearest->patch;
            evidence.source_model_cell = external ? nearest->patch : -1;
            evidence.source_surface = nearest->surface;
            evidence.max_prediction_error = error;evidence.max_support_distance = nearest_distance;
          }
        }
        // 有保留实测点的格必须由该观测恢复，不能在点不一致时退成“无点孔洞”。
        if (residual_by_cell.find(id) != residual_by_cell.end() && evidence.kind != 1) {
          valid = false;
          if (rejection.empty()) rejection = "support";
          break;
        }
        candidate.ceiling = ceiling;
        if (std::isnan(ceiling) || ceiling < candidate.ground + options.vehicle.lethalHeight()) {
          valid = false;
          if (rejection.empty()) rejection = "clearance";
          break;
        }
        local.push_back(std::move(candidate));
      }
      if (valid) {
        ++completion_stats.accepted_components;
        completion_stats.accepted_cells += local.size();
        completion_stats.accepted_points += recovered.size();
        proposed.insert(proposed.end(),local.begin(),local.end());
      } else {
        completion_stats.reject(rejection.empty() ? "support" : rejection);
      }
    }
    for (const auto& candidate : proposed) {
      const auto& evidence = candidate.evidence;
      const int id = evidence.index;
      map.ground_z[id] = candidate.ground;map.ceiling_z[id] = candidate.ceiling;
      map.non_low_ceiling_z[id] = candidate.ceiling;
      map.ground_patch[id] = evidence.source_patch;map.ground_surface[id] = evidence.source_surface;
      map.ground_model_cell[id] = evidence.source_model_cell;
      map.ground_evidence[id] = evidence.kind == 1 ? 2 : 3;
      map.region[id] = 0;map.lethal[id] = 0;map.cost[id] = 0.0;map.layer_mask[id] = layerBit(0);
      map.ground_completions.push_back(evidence);
    }
    completion_elapsed = Clock::now() - completion_started;
  }
  map.base_region = map.region;
  const auto appendRefinementStage = [&](const std::string& stage, Clock::duration elapsed,
      bool skipped, std::size_t input_count, const std::string& input_kind,
      std::size_t output_count, const std::string& output_kind,
      std::vector<std::pair<std::string, std::size_t>> metrics) {
    PipelineStageRecord record;
    record.stage = stage;
    record.elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(elapsed).count();
    record.skipped = skipped;
    record.input_count = input_count;
    record.input_kind = input_kind;
    record.output_count = output_count;
    record.output_kind = output_kind;
    record.metrics = std::move(metrics);
    map.refinement_stages.push_back(std::move(record));
  };
  PipelineStageRecord classification;
  classification.stage = "classification";
  classification.elapsed_ms = classification_elapsed_ms;
  classification.input_count = classification_input_points;
  classification.input_kind = "points";
  classification.output_count = count;
  classification.output_kind = "cells";
  classification.metrics = {{"supported_cells", classified_supported_cells},
                            {"pending_cells", classified_pending_cells},
                            {"occupied_cells", classified_occupied_cells}};
  map.refinement_stages.push_back(std::move(classification));
  appendRefinementStage("normalization", normalization_elapsed,
      !options.enable_ground_normalization, normalization_input_points, "points",
      normalization_stats.accepted_points, "points", normalization_stats.metrics());
  appendRefinementStage("ghost_removal", ghost_elapsed,
      !options.enable_ground_ghost_removal, ghost_input_points, "points",
      ghost_stats.accepted_points, "points", ghost_stats.metrics());
  auto completion_metrics = completion_stats.metrics();
  const std::size_t recovered_cells = static_cast<std::size_t>(std::count_if(
      map.ground_completions.begin(), map.ground_completions.end(),
      [](const GroundCompletion& record) { return record.kind == 1; }));
  completion_metrics.emplace_back("recovered_cells", recovered_cells);
  completion_metrics.emplace_back("inferred_cells", map.ground_completions.size() - recovered_cells);
  appendRefinementStage("completion", completion_elapsed,
      !options.enable_ground_completion, completion_input_cells, "cells",
      completion_stats.accepted_cells, "cells", std::move(completion_metrics));
  if (!options.enable_inflation) return map;
  const int inflate_cells = static_cast<int>(
      std::ceil(options.vehicle.inflationRadius() / map.resolution));
  if (inflate_cells > 0) {
    for (int row = 0; row < map.rows; ++row) {
      for (int col = 0; col < map.cols; ++col) {
        if (!map.lethal[static_cast<std::size_t>(map.index(row, col))]) continue;
        for (int dr = -inflate_cells; dr <= inflate_cells; ++dr) {
          for (int dc = -inflate_cells; dc <= inflate_cells; ++dc) {
            if (dr * dr + dc * dc > inflate_cells * inflate_cells) continue;
            const int rr = row + dr;
            const int cc = col + dc;
            if (!map.inBounds(rr, cc)) continue;
            const int id = map.index(rr, cc);
            if (!std::isfinite(map.ground_z[static_cast<std::size_t>(id)]) ||
                map.lethal[static_cast<std::size_t>(id)]) {
              continue;
            }
            map.inflated[static_cast<std::size_t>(id)] = 1;
            if (map.region[static_cast<std::size_t>(id)] == 0 ||
                map.region[static_cast<std::size_t>(id)] == 3) {
              map.region[static_cast<std::size_t>(id)] = 4;
              map.cost[static_cast<std::size_t>(id)] = 35.0;
            }
          }
        }
      }
    }
  }
  return map;
}

Costmap buildLocalCostmap(const CloudPtr& cloud, const GroundResult& ground,
                         const PipelineOptions& options) {
  return CostmapAdapter::convert(cloud, ground, options);
}

}  // namespace pcdnav
