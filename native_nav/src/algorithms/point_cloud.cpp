#include "pcdnav/algorithms/point_cloud.hpp"
#include "pcdnav/algorithms/costmap.hpp"
#include "detail/cloud_geometry.hpp"
#include "pcdnav/parallel.hpp"
#include <pcl/filters/voxel_grid.h>
#include <pcl/search/kdtree.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>
#ifdef _OPENMP
#include <omp.h>
#endif
namespace pcdnav {
using algorithm_detail::makeCloud;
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
  ground.fragment_rejected = makeCloud();
  ground.fragment_candidate_attempts = 0;
  if (!options.enable_post_noise_filter || ground.obstacles->empty()) {
    ground.post_noise_ms = 0;
    return;
  }
  if (options.enable_fragment_filter &&
      (!std::isfinite(options.ghost_max_depth) || options.ghost_max_depth <= 0.0 ||
       options.ghost_max_depth > .18 || options.ghost_max_points < 1 ||
       options.ghost_max_points > 12 || options.ghost_max_cells < 1 ||
       options.ghost_max_cells > 4 || !std::isfinite(options.resolution) ||
       options.resolution <= 0.0)) {
    throw std::invalid_argument("非地面小簇审核参数超出安全边界");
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

  // 半径滤波会保留互相支持的小密簇。只审核完整非地面连通簇，不能从墙体
  // 或大灰区中截取少量点。负残差及真实地面包围证据均不足时保留原占据。
  const double depth = std::min({options.ground.max_step,
      options.ground.inlier_threshold + options.ground.classification_threshold,
      options.ghost_max_depth});
  const auto negativeFragmentPoint = [&](std::size_t id) {
    const double relative = ground.relative->points[id].z;
    return std::isfinite(relative) && relative < -options.ground.classification_threshold &&
           relative >= -depth;
  };
  if (options.enable_fragment_filter && ground.ground && !ground.ground->empty() &&
      options.ground.support_radius > 0.0 && depth > options.ground.classification_threshold &&
      std::any_of(ground.relative->begin(), ground.relative->end(), [&](const PointT& point) {
        return std::isfinite(point.z) && point.z < -options.ground.classification_threshold &&
               point.z >= -depth;
      })) {
    pcl::search::KdTree<PointT> obstacle_tree(false), ground_tree(false), radius_rejected_tree(false);
    obstacle_tree.setInputCloud(ground.obstacles);
    const bool has_radius_rejected = !ground.post_noise_rejected->empty();
    if (has_radius_rejected) radius_rejected_tree.setInputCloud(ground.post_noise_rejected);
    bool support_tree_ready = false;
    std::vector<std::uint8_t> visited(ground.obstacles->size(), 0), drop(visited.size(), 0);
    std::vector<std::vector<int>> eligible_components;
    std::vector<int> neighbours;
    std::vector<float> distances;
    const int limit = options.ghost_max_points;
    for (std::size_t seed = 0; seed < ground.obstacles->size(); ++seed) {
      if (visited[seed] || !negativeFragmentPoint(seed)) continue;
      ++ground.fragment_candidate_attempts;
      std::vector<int> component{static_cast<int>(seed)};
      visited[seed] = 1;
      bool accepted = true;
      for (std::size_t head = 0; head < component.size() && accepted; ++head) {
        const int id = component[head];
        if (!negativeFragmentPoint(static_cast<std::size_t>(id))) {
          accepted = false;
          break;
        }
        // 半径滤波剔除的稀疏点仍可能是实体的连接证据，不能因桥点消失而批准删簇。
        if (has_radius_rejected && radius_rejected_tree.radiusSearch(
                ground.obstacles->points[id], options.post_noise_radius,
                neighbours, distances, 1U) > 0) {
          accepted = false;
          break;
        }
        // 查询限额只用于否决大簇，达到上限时绝不批准删除截断的簇。
        const int found = obstacle_tree.radiusSearch(ground.obstacles->points[id],
            options.post_noise_radius, neighbours, distances, static_cast<unsigned int>(limit + 1));
        if (found > limit) { accepted = false; break; }
        for (int other : neighbours) {
          if (visited[static_cast<std::size_t>(other)]) {
            // 相连的旧候选可能因大簇/实体证据被否决，不能把未遍历部分当成新小簇。
            if (std::find(component.begin(), component.end(), other) == component.end()) {
              accepted = false;
              break;
            }
            continue;
          }
          visited[static_cast<std::size_t>(other)] = 1;
          component.push_back(other);
          if (component.size() > static_cast<std::size_t>(limit)) { accepted = false; break; }
        }
      }
      if (!accepted) continue;
      double min_x = std::numeric_limits<double>::infinity(), min_y = min_x;
      double max_x = -min_x, max_y = -min_x;
      for (int id : component) {
        const auto& point = ground.obstacles->points[id];
        min_x = std::min(min_x, static_cast<double>(point.x));
        max_x = std::max(max_x, static_cast<double>(point.x));
        min_y = std::min(min_y, static_cast<double>(point.y));
        max_y = std::max(max_y, static_cast<double>(point.y));
      }
      // 单轴不超过一格，即任何地图原点下最多跨2×2格；共享上限仍可收紧。
      const int maximum_cells = (max_x > min_x ? 2 : 1) * (max_y > min_y ? 2 : 1);
      if (max_x - min_x > options.resolution || max_y - min_y > options.resolution ||
          maximum_cells > options.ghost_max_cells) continue;
      if (!support_tree_ready) {
        ground_tree.setInputCloud(ground.ground);
        support_tree_ready = true;
      }
      for (int id : component) {
        const auto& point = ground.obstacles->points[id];
        const double source_z = point.z - ground.relative->points[id].z;
        const PointT query(point.x, point.y, static_cast<float>(source_z));
        ground_tree.radiusSearch(query, options.ground.support_radius, neighbours, distances);
        unsigned quadrants = 0;
        int support = 0;
        const double margin = options.resolution * .1;
        for (std::size_t i = 0; i < neighbours.size(); ++i) {
          const auto& observation = ground.ground->points[neighbours[i]];
          // 实测地面必须与分离阶段参考一致；跨层、凹陷或明显坡差均不删除。
          if (std::fabs(observation.z - source_z) > options.ground.classification_threshold) {
            accepted = false;
            break;
          }
          ++support;
          const double dx = observation.x - point.x, dy = observation.y - point.y;
          if (std::fabs(dx) >= margin && std::fabs(dy) >= margin) {
            quadrants |= 1U << ((dx > 0.0 ? 1 : 0) + (dy > 0.0 ? 2 : 0));
          }
        }
        if (!accepted || support < std::max(6, options.ground.min_inliers) || quadrants != 15U) {
          accepted = false;
          break;
        }
      }
      if (accepted) eligible_components.push_back(std::move(component));
    }
    if (!eligible_components.empty() && options.enable_ground_ghost_removal) {
      // 局部四象限支撑不能独立证明噪声；复用原残影审核的道路邻格、实体与净空门禁。
      // 仅在整个簇已被原流程批准为残影时提前移出输入，不能绕过待定占据保护。
      auto source = makeCloud();
      source->reserve(ground.ground->size() + ground.obstacles_before_noise->size());
      for (const auto& point : ground.ground->points) source->push_back(point);
      for (const auto& point : ground.obstacles_before_noise->points) source->push_back(point);
      const auto evidence = CostmapAdapter::convert(source, ground, options);
      for (const auto& component : eligible_components) {
        const bool approved = std::all_of(component.begin(), component.end(), [&](int id) {
          const auto& point = ground.obstacles->points[id];
          return std::any_of(evidence.removed_ghost_points->begin(), evidence.removed_ghost_points->end(),
              [&](const PointT& approved_point) {
                return point.x == approved_point.x && point.y == approved_point.y && point.z == approved_point.z;
              });
        });
        if (approved) for (int id : component) drop[static_cast<std::size_t>(id)] = 1;
      }
    }
    auto kept = makeCloud(), relative = makeCloud();
    kept->is_dense = ground.obstacles->is_dense;
    relative->is_dense = ground.relative->is_dense;
    for (std::size_t id = 0; id < ground.obstacles->size(); ++id) {
      if (drop[id]) {
        ground.fragment_rejected->push_back(ground.obstacles->points[id]);
        ground.post_noise_rejected->push_back(ground.obstacles->points[id]);
      } else {
        kept->push_back(ground.obstacles->points[id]);
        relative->push_back(ground.relative->points[id]);
      }
    }
    ground.obstacles = std::move(kept);
    ground.relative = std::move(relative);
  }
  ground.post_noise_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::steady_clock::now() - started).count();
}
}
