#include "pcdnav/algorithms/ground.hpp"
#include "pcdnav/backends/ground.hpp"
#include "pcdnav/parallel.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>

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

void testLocalGroundIsDeterministicAcrossThreads() {
  const CloudPtr cloud = flatCloud();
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
    testThreadLimitValidation();
  } catch (const std::exception& error) {
    std::cerr << "并行地面分离测试失败：" << error.what() << '\n';
    return 1;
  }
  std::cout << "并行地面分离测试通过\n";
  return 0;
}
