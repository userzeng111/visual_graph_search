#include "pcdnav/algorithms/ground.hpp"
#include "detail/cloud_geometry.hpp"
#include "detail/ground_support.hpp"
#include "pcdnav/parallel.hpp"
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <random>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>
namespace pcdnav {
namespace {
using namespace algorithm_detail;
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
}
using namespace algorithm_detail;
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
}
