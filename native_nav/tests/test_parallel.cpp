#include "pcdnav/algorithms/ground.hpp"
#include "pcdnav/algorithms/costmap.hpp"
#include "pcdnav/backends/ground.hpp"
#include "pcdnav/parallel.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using namespace pcdnav;

void require(bool condition, const std::string& message) {
  if (!condition) throw std::runtime_error(message);
}

CloudPtr flatCloud() {
  CloudPtr cloud(new CloudT);
  for (int ix = 0; ix <= 59; ++ix) {
    for (int iy = 0; iy <= 29; ++iy) {
      const float x = static_cast<float>(ix) * .2F;
      const float y = static_cast<float>(iy) * .2F;
      cloud->push_back(PointT{x, y, .01F * x + .005F * y});
    }
  }
  return cloud;
}

void requireSameCloud(const CloudPtr& first, const CloudPtr& second,
                      const char* name) {
  require(first && second && first->size() == second->size(),
          std::string(name) + " 点数随线程数变化");
  for (std::size_t i = 0; i < first->size(); ++i) {
    const auto& a = first->points[i];
    const auto& b = second->points[i];
    require(a.x == b.x && a.y == b.y && a.z == b.z,
            std::string(name) + " 点序或坐标随线程数变化");
  }
}

void requireSameGround(const GroundResult& first, const GroundResult& second) {
  require(first.patches.size() == second.patches.size(),
          "自实现局部块数量随线程数变化");
  for (std::size_t i = 0; i < first.patches.size(); ++i) {
    const auto& a = first.patches[i];
    const auto& b = second.patches[i];
    require(a.x == b.x && a.y == b.y && a.size == b.size &&
                a.points == b.points && a.inliers == b.inliers &&
                a.recovered == b.recovered,
            "局部块几何或支持数量随线程数变化");
    require(a.plane.a == b.plane.a && a.plane.b == b.plane.b &&
                a.plane.c == b.plane.c && a.plane.rms == b.plane.rms &&
                a.plane.inlier_ratio == b.plane.inlier_ratio &&
                a.plane.valid == b.plane.valid,
            "RANSAC 平面随线程数变化");
    require(a.local_surfaces.size() == b.local_surfaces.size(),
            "局部生长面数量随线程数变化");
    for (std::size_t j = 0; j < a.local_surfaces.size(); ++j) {
      const auto& x = a.local_surfaces[j];
      const auto& y = b.local_surfaces[j];
      require(x.support == y.support && x.plane.a == y.plane.a &&
                  x.plane.b == y.plane.b && x.plane.c == y.plane.c &&
                  x.plane.valid == y.plane.valid,
              "局部区域生长结果随线程数变化");
    }
  }
  requireSameCloud(first.candidates, second.candidates, "RANSAC候选");
  requireSameCloud(first.ground, second.ground, "地面");
  requireSameCloud(first.obstacles, second.obstacles, "非地面");
  requireSameCloud(first.relative, second.relative, "相对高度");
}

void requireSameCsf(const GroundResult& first, const GroundResult& second) {
  require(first.terrain && second.terrain, "CSF 未生成地形栅格");
  require(first.terrain->rows == second.terrain->rows &&
              first.terrain->cols == second.terrain->cols &&
              first.terrain->origin_x == second.terrain->origin_x &&
              first.terrain->origin_y == second.terrain->origin_y &&
              first.terrain->resolution == second.terrain->resolution,
          "CSF 地形几何随线程数变化");
  require(first.terrain->height.size() == second.terrain->height.size() &&
              first.terrain->observed == second.terrain->observed,
          "CSF 地形栅格尺寸或观测标记随线程数变化");
  for (std::size_t i = 0; i < first.terrain->height.size(); ++i) {
    const double a = first.terrain->height[i];
    const double b = second.terrain->height[i];
    require((std::isnan(a) && std::isnan(b)) || a == b,
            "CSF 布料采样结果随线程数变化");
  }
  requireSameCloud(first.model_points, second.model_points, "CSF模型");
  requireSameCloud(first.ground, second.ground, "CSF地面");
  requireSameCloud(first.obstacles, second.obstacles, "CSF非地面");
}

GroundOptions deterministicGroundOptions() {
  GroundOptions options;
  options.voxel_xy = 6.0;
  options.low_percentile = 100.0;
  options.inlier_threshold = .05;
  options.classification_threshold = .03;
  options.min_normal_z = .9;
  options.iterations = 80;
  options.min_inliers = 6;
  options.max_rms = .02;
  options.min_inlier_ratio = .5;
  options.min_coverage_ratio = .2;
  options.cluster_tolerance = .8;
  return options;
}

void requireSameDoubles(const std::vector<double>& first,
                        const std::vector<double>& second,
                        const char* name) {
  require(first.size() == second.size(),
          std::string(name) + " 数量随线程数变化");
  for (std::size_t i = 0; i < first.size(); ++i) {
    require((std::isnan(first[i]) && std::isnan(second[i])) ||
                first[i] == second[i],
            std::string(name) + " 数值随线程数变化");
  }
}

void testCostmapFinalCellsAreDeterministicAcrossThreads() {
  const CloudPtr cloud = flatCloud();
  const GroundOptions ground_options = deterministicGroundOptions();
  const GroundResult ground = fitLocalGround(cloud, ground_options, 1);
  PipelineOptions serial_options;
  serial_options.ground = ground_options;
  serial_options.resolution = .1;
  serial_options.processing_threads = 1;
  serial_options.enable_ground_completion = false;
  PipelineOptions parallel_options = serial_options;
  parallel_options.processing_threads = 4;

  const Costmap serial = CostmapAdapter::convert(cloud, ground, serial_options);
  const Costmap parallel = CostmapAdapter::convert(cloud, ground, parallel_options);
  require(serial.region.size() >= 1024,
          "代价图用例没有覆盖并行逐格分类阈值");
  require(serial.rows == parallel.rows && serial.cols == parallel.cols &&
              serial.origin_x == parallel.origin_x &&
              serial.origin_y == parallel.origin_y,
          "代价图几何随线程数变化");
  require(serial.region == parallel.region &&
              serial.base_region == parallel.base_region &&
              serial.lethal == parallel.lethal &&
              serial.inflated == parallel.inflated &&
              serial.layer_mask == parallel.layer_mask &&
              serial.unclassified == parallel.unclassified &&
              serial.occupied == parallel.occupied &&
              serial.ground_patch == parallel.ground_patch &&
              serial.ground_surface == parallel.ground_surface &&
              serial.ground_model_cell == parallel.ground_model_cell &&
              serial.ground_evidence == parallel.ground_evidence,
          "代价图分类或来源数组随线程数变化");
  requireSameDoubles(serial.ground_z, parallel.ground_z, "代价图地面高程");
  requireSameDoubles(serial.reference_ground_z, parallel.reference_ground_z,
                     "代价图参考地面高程");
  requireSameDoubles(serial.ceiling_z, parallel.ceiling_z, "代价图障碍顶高程");
  requireSameDoubles(serial.non_low_ceiling_z, parallel.non_low_ceiling_z,
                     "代价图非低障顶高程");
  requireSameDoubles(serial.cost, parallel.cost, "代价图通行代价");
  requireSameCloud(serial.low_points, parallel.low_points, "代价图低障点");
  requireSameCloud(serial.body_points, parallel.body_points, "代价图车体障碍点");
  requireSameCloud(serial.high_points, parallel.high_points, "代价图高空障碍点");
  requireSameCloud(serial.unclassified_points, parallel.unclassified_points,
                   "代价图待定点");
}

void testLocalGroundIsDeterministicAcrossThreads() {
  const CloudPtr cloud = flatCloud();
  const GroundOptions options = deterministicGroundOptions();

  const GroundResult serial = fitLocalGround(cloud, options, 1);
  const GroundResult parallel = fitLocalGround(cloud, options, 4);
  require(serial.patches.size() > 1, "并行用例没有覆盖多个局部块");
  require(std::any_of(serial.patches.begin(), serial.patches.end(),
                      [](const LocalPlane& patch) {
                        return std::any_of(
                            patch.local_surfaces.begin(), patch.local_surfaces.end(),
                            [](const LocalSurface& surface) {
                              return surface.plane.valid;
                            });
                      }),
          "并行用例没有覆盖局部区域生长面");
  requireSameGround(serial, parallel);
}

void testCsfSamplingIsDeterministicAcrossThreads() {
  PipelineOptions serial_options;
  serial_options.ground_backend = "csf";
  serial_options.csf_resolution = .5;
  serial_options.csf_iterations = 10;
  serial_options.enable_post_noise_filter = false;
  serial_options.processing_threads = 1;
  PipelineOptions parallel_options = serial_options;
  parallel_options.processing_threads = 4;
  const CloudPtr cloud = flatCloud();
  const GroundResult serial = extractGround(cloud, serial_options);
  const GroundResult parallel = extractGround(cloud, parallel_options);
  requireSameCsf(serial, parallel);
}

void testThreadLimitValidation() {
  bool rejected = false;
  try {
    (void)processingThreadCount(65);
  } catch (const std::invalid_argument&) {
    rejected = true;
  }
  require(rejected, "超过线程数上限时未报参数错误");
}

}  // namespace

int main() {
  try {
    testLocalGroundIsDeterministicAcrossThreads();
    testCsfSamplingIsDeterministicAcrossThreads();
    testCostmapFinalCellsAreDeterministicAcrossThreads();
    testThreadLimitValidation();
  } catch (const std::exception& error) {
    std::cerr << "并行地面分离测试失败：" << error.what() << '\n';
    return 1;
  }
  std::cout << "并行地面分离测试通过\n";
  return 0;
}
