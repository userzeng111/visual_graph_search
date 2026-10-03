#include "pcdnav/core.hpp"

#include <pcl/filters/radius_outlier_removal.h>

#include <cmath>
#include <iostream>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using namespace pcdnav;

void require(bool condition, const std::string& message) {
  if (!condition) throw std::runtime_error(message);
}

CloudPtr makeCloud() { return CloudPtr(new CloudT()); }

void add(const CloudPtr& cloud, float x, float y, float z) {
  cloud->push_back(PointT(x, y, z));
}

void requireSamePoints(const CloudPtr& actual, const CloudPtr& expected,
                       const std::string& message) {
  require(actual && expected && actual->size() == expected->size(), message + "点数不同");
  for (std::size_t i = 0; i < actual->size(); ++i) {
    const auto& a = actual->points[i];
    const auto& e = expected->points[i];
    require(a.x == e.x && a.y == e.y && a.z == e.z,
            message + "点序或坐标不同，索引=" + std::to_string(i));
  }
}

struct OracleResult {
  CloudPtr kept = makeCloud();
  CloudPtr rejected = makeCloud();
  std::vector<int> kept_indices;
};

OracleResult pclOracle(const CloudPtr& input, double radius, int min_neighbors) {
  OracleResult result;
  pcl::RadiusOutlierRemoval<PointT> filter(true);
  filter.setInputCloud(input);
  filter.setRadiusSearch(radius);
  filter.setMinNeighborsInRadius(min_neighbors);
  filter.filter(*result.kept);
  const auto removed = filter.getRemovedIndices();
  std::vector<std::uint8_t> is_removed(input->size(), 0);
  if (removed) {
    for (const int index : *removed) {
      if (index >= 0 && static_cast<std::size_t>(index) < input->size()) {
        is_removed[static_cast<std::size_t>(index)] = 1;
        result.rejected->push_back(input->points[static_cast<std::size_t>(index)]);
      }
    }
  }
  for (std::size_t index = 0; index < input->size(); ++index) {
    if (is_removed[index] == 0) result.kept_indices.push_back(static_cast<int>(index));
  }
  return result;
}

CloudPtr makeMixedCloud(bool dense) {
  auto points = makeCloud();
  // 垂直牆面：邊緣點也應有足夠的三維鄰居。
  for (int y = 0; y < 7; ++y) {
    for (int z = 0; z < 7; ++z) {
      add(points, 0.0F, y * 0.1F, z * 0.1F + 2.0F);
    }
  }
  // 細柱：四個方位環繞中心線，沿高度連續。
  for (int z = 0; z < 12; ++z) {
    const float h = z * 0.1F;
    add(points, 3.00F, 0.00F, h);
    add(points, 3.08F, 0.00F, h);
    add(points, 3.00F, 0.08F, h);
    add(points, 2.92F, 0.00F, h);
    add(points, 3.00F, -0.08F, h);
  }
  // 一個貼近地面的非地面孤點；地面附近點本身不應替它提供支撐。
  add(points, 6.0F, 6.0F, 0.08F);
  // 與上一個孤點空間分離的兩點對，用於半徑邊界等價檢查。
  add(points, 9.0F, 0.0F, 0.0F);
  add(points, 9.25F, 0.0F, 0.0F);
  points->is_dense = dense;
  return points;
}

void compareAgainstPcl(bool dense) {
  const auto points = makeMixedCloud(dense);
  constexpr double radius = 0.25;
  constexpr int min_neighbors = 3;
  const OracleResult expected = pclOracle(points, radius, min_neighbors);

  CloudPtr rejected_one;
  std::vector<int> kept_one;
  const CloudPtr actual_one = removeIsolatedPoints(
      points, radius, min_neighbors, rejected_one, 1, &kept_one);
  requireSamePoints(actual_one, expected.kept, "串行结果与 PCL ROR 不等价：");
  requireSamePoints(rejected_one, expected.rejected, "串行剔除点与 PCL ROR 不等价：");
  require(kept_one == expected.kept_indices,
          "串行保留索引与 PCL ROR 不等价");

  CloudPtr rejected_many;
  std::vector<int> kept_many;
  const CloudPtr actual_many = removeIsolatedPoints(
      points, radius, min_neighbors, rejected_many, 4, &kept_many);
  requireSamePoints(actual_many, expected.kept, "并行结果与 PCL ROR 不等价：");
  requireSamePoints(rejected_many, expected.rejected,
                    "并行剔除点与 PCL ROR 不等价：");
  require(kept_many == expected.kept_indices,
          "并行保留索引与 PCL ROR 不等价");

  bool kept_wall = false;
  bool kept_pole = false;
  for (const auto& point : actual_many->points) {
    kept_wall = kept_wall || (point.x == 0.0F && point.y <= 0.6F && point.z >= 2.0F);
    kept_pole = kept_pole || (point.x >= 2.9F && point.x <= 3.1F && point.z <= 1.1F);
  }
  require(kept_wall && kept_pole, "牆面或細柱的局部連續點被整體誤刪");
}

void compareFixture(const CloudPtr& points, double radius, int min_neighbors,
                    const std::string& name) {
  const OracleResult expected = pclOracle(points, radius, min_neighbors);
  for (const int threads : {1, 4}) {
    CloudPtr rejected;
    std::vector<int> kept_indices;
    const CloudPtr actual = removeIsolatedPoints(
        points, radius, min_neighbors, rejected, threads, &kept_indices);
    requireSamePoints(actual, expected.kept, name + "保留点与 PCL ROR 不等价：");
    requireSamePoints(rejected, expected.rejected,
                      name + "剔除点与 PCL ROR 不等价：");
    require(kept_indices == expected.kept_indices,
            name + "保留索引与 PCL ROR 不等价");
  }
}

void testRadiusBoundaryAndRandomCloud() {
  auto boundary = makeCloud();
  add(boundary, 0.0F, 0.0F, 0.0F);
  add(boundary, 0.25F, 0.0F, 0.0F);
  add(boundary, 2.0F, 0.0F, 0.0F);
  const OracleResult boundary_expected = pclOracle(boundary, 0.25, 1);
  require(boundary_expected.kept->size() == 2,
          "PCL oracle 对恰在半径边界上的邻居行为与预期不符");
  compareFixture(boundary, 0.25, 1, "半径边界用例");
  auto boundary_non_dense = makeCloud();
  add(boundary_non_dense, 0.0F, 0.0F, 0.0F);
  add(boundary_non_dense, 0.25F, 0.0F, 0.0F);
  add(boundary_non_dense, 2.0F, 0.0F, 0.0F);
  boundary_non_dense->is_dense = false;
  compareFixture(boundary_non_dense, 0.25, 1, "非 dense 半径边界用例");

  auto random_points = makeCloud();
  std::mt19937 generator(0x30A17U);
  std::uniform_real_distribution<float> offset(-0.12F, 0.12F);
  for (int cluster = 0; cluster < 4; ++cluster) {
    const float cx = static_cast<float>(cluster * 2);
    for (int i = 0; i < 80; ++i) {
      add(random_points, cx + offset(generator), offset(generator),
          1.0F + offset(generator));
    }
  }
  add(random_points, 20.0F, 20.0F, 20.0F);
  compareFixture(random_points, 0.18, 4, "固定随机点云");
}

void testPostGroundFilteringAndRelativeAlignment() {
  GroundResult ground;
  add(ground.ground, 40.0F, 40.0F, 0.0F); // 即使孤立也不能被非地面滤波改动。
  for (int y = 0; y < 7; ++y) {
    for (int z = 0; z < 7; ++z) {
      const PointT point(0.0F, y * 0.1F, z * 0.1F + 2.0F);
      ground.obstacles->push_back(point);
      ground.relative->push_back(PointT(point.x, point.y, point.z - 2.0F));
    }
  }
  const PointT isolated(8.0F, 8.0F, 0.08F);
  ground.obstacles->push_back(isolated);
  ground.relative->push_back(PointT(isolated.x, isolated.y, 0.08F));
  const std::size_t before_ground = ground.ground->size();
  const std::size_t before_obstacles = ground.obstacles->size();

  PipelineOptions options;
  options.post_noise_radius = 0.25;
  options.post_noise_min_neighbors = 3;
  options.processing_threads = 1;
  filterNonGroundPoints(ground, options);

  require(ground.obstacles_before_noise->size() == before_obstacles,
          "未保存二次去噪前非地面点");
  require(ground.post_noise_rejected->size() == 1,
          "未单独记录二次去噪剔除的孤点");
  require(ground.obstacles->size() + ground.post_noise_rejected->size() ==
              before_obstacles,
          "二次去噪前后非地面点数量不守恒");
  require(ground.ground->size() == before_ground &&
              ground.ground->points.front().x == 40.0F,
          "二次去噪改动了已分离地面点");
  require(ground.relative->size() == ground.obstacles->size(),
          "二次去噪后相对高度点没有同步筛选");
  for (std::size_t i = 0; i < ground.obstacles->size(); ++i) {
    const auto& obstacle = ground.obstacles->points[i];
    const auto& relative = ground.relative->points[i];
    require(obstacle.x == relative.x && obstacle.y == relative.y &&
                std::fabs((obstacle.z - relative.z) - 2.0F) < 1e-6F,
            "相对高度点顺序未与保留障碍点对齐");
  }
}

void testDisabledAndInvalidConfiguration() {
  GroundResult ground;
  add(ground.obstacles, 1.0F, 2.0F, 3.0F);
  add(ground.relative, 1.0F, 2.0F, 0.5F);
  const auto original = ground.obstacles;
  PipelineOptions options;
  options.enable_post_noise_filter = false;
  filterNonGroundPoints(ground, options);
  require(ground.obstacles == original && ground.obstacles_before_noise == original &&
              ground.obstacles->size() == 1 && ground.post_noise_rejected->empty(),
          "关闭二次去噪时应原样保留非地面点");
  require(ground.relative->size() == 1 && ground.relative->points[0].z == 0.5F,
          "关闭二次去噪时相对高度被改动");

  options.enable_post_noise_filter = true;
  options.post_noise_radius = 0.0;
  bool rejected = false;
  try {
    filterNonGroundPoints(ground, options);
  } catch (const std::invalid_argument&) {
    rejected = true;
  }
  require(rejected, "启用二次去噪时未拒绝无效半径");

  const auto empty = makeCloud();
  CloudPtr rejected_points;
  bool invalid_threads_rejected = false;
  try {
    removeIsolatedPoints(empty, 0.35, 3, rejected_points, -1);
  } catch (const std::invalid_argument&) {
    invalid_threads_rejected = true;
  }
  require(invalid_threads_rejected, "空点云路径未校验线程数");
}

}  // namespace

int main() {
  try {
    compareAgainstPcl(true);
    compareAgainstPcl(false);
    testRadiusBoundaryAndRandomCloud();
    testPostGroundFilteringAndRelativeAlignment();
    testDisabledAndInvalidConfiguration();
    std::cout << "孤立点去噪测试通过\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
