#include "pcdnav/algorithms/planning.hpp"
#include "../src/algorithms/planning/detail/planning.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>

namespace {

using pcdnav::Costmap;
using pcdnav::PathPoint;
using pcdnav::PlannerOptions;
using pcdnav::Vehicle;
using pcdnav::algorithm_detail::VehicleTraversal;

void require(bool condition, const std::string& message) {
  if (!condition) throw std::runtime_error(message);
}

Costmap makeMap(int rows = 80, int cols = 80, double resolution = 0.2) {
  Costmap cm;
  cm.rows = rows;
  cm.cols = cols;
  cm.resolution = resolution;
  const size_t count = static_cast<size_t>(rows) * cols;
  cm.region.assign(count, 0);
  cm.lethal.assign(count, 0);
  cm.inflated.assign(count, 0);
  cm.ground_z.assign(count, 1.25);
  cm.ceiling_z.assign(count, std::numeric_limits<double>::infinity());
  cm.cost.assign(count, 0.0);
  return cm;
}

void testPoseFootprintAndClearance() {
  Costmap cm = makeMap();
  Vehicle vehicle;
  vehicle.length = 1.0;
  vehicle.width = 0.6;
  vehicle.safety_margin = 0.1;
  vehicle.height = 1.2;
  vehicle.headroom = 0.3;
  PathPoint pose{4.0, 4.0, 0.0, 0.0};
  require(pcdnav::isPoseFree(cm, vehicle, pose), "空闲矩形足迹应可通行");

  int row = 0;
  int col = 0;
  cm.worldToCell(4.4, 4.0, row, col);
  cm.lethal[cm.index(row, col)] = 1;
  require(!pcdnav::isPoseFree(cm, vehicle, pose), "足迹覆盖原始致命格必须失败");
  cm.lethal[cm.index(row, col)] = 0;
  cm.inflated[cm.index(row, col)] = 1;
  require(pcdnav::isPoseFree(cm, vehicle, pose), "足迹检查不得重复读取膨胀层");
  cm.inflated[cm.index(row, col)] = 0;
  cm.region[cm.index(row, col)] = 5;
  require(!pcdnav::isPoseFree(cm, vehicle, pose), "未知格必须不可通行");
  cm.region[cm.index(row, col)] = 0;
  cm.ceiling_z[cm.index(row, col)] = cm.ground_z[cm.index(row, col)] + 1.0;
  require(!pcdnav::isPoseFree(cm, vehicle, pose), "车高净空不足必须失败");
}

void testRotatedFootprintCornerAndFarCoordinate() {
  Costmap cm = makeMap(20, 20, 1.0);
  Vehicle vehicle;
  vehicle.length = 2.0;
  vehicle.width = 0.5;
  vehicle.safety_margin = 0.0;
  PathPoint pose{5.5, 5.5, 0.78539816339744830962, 0.0};
  // 该格只与 45 度车体的一段角部相交，旧采样网格不会取到此格中的点。
  int row = 0;
  int col = 0;
  cm.worldToCell(5.7, 6.1, row, col);
  cm.lethal[cm.index(row, col)] = 1;
  require(!pcdnav::isPoseFree(cm, vehicle, pose), "旋转车体角部相交的致命格必须失败");
  cm.lethal[cm.index(row, col)] = 0;
  require(pcdnav::isPoseFree(cm, vehicle, pose), "移除角部障碍后旋转车体应可通行");
  pose.x = std::numeric_limits<double>::max();
  require(!pcdnav::isPoseFree(cm, vehicle, pose), "超出整型栅格范围的位置必须安全失败");
  require(pcdnav::planGridAStar(cm, pose.x, pose.y, 6.5, 6.5).empty(),
          "超出整型栅格范围的栅格规划请求必须安全失败");
}

void testGridPathCarriesGroundAndYaw() {
  Costmap cm = makeMap();
  const auto path = pcdnav::planGridAStar(cm, 1.0, 1.0, 8.0, 5.0);
  require(path.size() > 2, "开放地图应有栅格路径");
  const PathPoint& previous = path[path.size() - 2];
  const PathPoint& last = path.back();
  const double expected_yaw = std::atan2(last.y - previous.y, last.x - previous.x);
  const double yaw_error = std::atan2(std::sin(last.yaw - expected_yaw),
                                      std::cos(last.yaw - expected_yaw));
  require(std::abs(yaw_error) < 1e-9, "末端航向必须保持最后一段方向");
  for (const auto& pose : path) {
    require(std::abs(pose.z - 1.25) < 1e-9, "路径点必须携带局部地面高度");
  }
}

void testAutoGoalsUsesLargestComponent() {
  Costmap cm = makeMap(30, 60, 0.2);
  Vehicle vehicle;
  vehicle.length = 1.0;
  vehicle.width = 0.6;
  vehicle.safety_margin = 0.05;
  for (int row = 0; row < cm.rows; ++row) {
    cm.lethal[cm.index(row, 20)] = 1;
  }
  PathPoint start;
  PathPoint goal;
  require(pcdnav::autoGoals(cm, vehicle, start, goal), "最大连通域应能生成自动起终点");
  require(start.x > 4.0 && goal.x > 4.0, "自动点应落在更大的右侧连通域");
  require(std::hypot(start.x - goal.x, start.y - goal.y) > 3.0,
          "自动起终点应保持合理距离");
  require(!std::isfinite(start.yaw) && !std::isfinite(goal.yaw),
          "自动端点必须保留由调用方按相邻点推导航向的语义");
  const double yaw = std::atan2(goal.y - start.y, goal.x - start.x);
  PathPoint checked_start = start;
  PathPoint checked_goal = goal;
  checked_start.yaw = yaw;
  checked_goal.yaw = yaw;
  require(pcdnav::isPoseFree(cm, vehicle, checked_start) &&
              pcdnav::isPoseFree(cm, vehicle, checked_goal),
          "自动端点按最终连线航向必须通过车辆足迹检查");
  PlannerOptions options;
  options.time_limit_s = 3.0;
  options.max_expansions = 100000;
  const auto plan = pcdnav::planWaypoints(cm, vehicle, {start, goal}, options);
  require(plan.success && !plan.fallback,
          "车辆安全直线段上的默认 Hybrid 路径必须成功且不可回退");
}

void testThinWallBetweenLineSamplesIsRejected() {
  Costmap cm = makeMap(100, 200, 0.01);
  Vehicle vehicle;
  vehicle.length = 0.02;
  vehicle.width = 0.02;
  vehicle.safety_margin = 0.0;
  const PathPoint from{0.525, 0.505, 0.0, 0.0};
  const PathPoint to{1.525, 0.505, 0.0, 0.0};
  cm.lethal[cm.index(50, 100)] = 1;
  VehicleTraversal traversal(cm, false);
  require(!pcdnav::algorithm_detail::sweepCurveFree(cm, vehicle, from, 0.0,
              std::numeric_limits<double>::quiet_NaN(), traversal),
          "零长度扫掠也必须拒绝无效曲率");
  require(!pcdnav::algorithm_detail::sweepLineFree(cm, vehicle, from,
              {std::numeric_limits<double>::max(), from.y, 0.0, 0.0}, traversal),
          "无法用整型表示的扫掠采样数必须安全失败");

  for (int i = 0; i <= 20; ++i) {
    const double x = from.x + (to.x - from.x) * static_cast<double>(i) / 20.0;
    require(traversal.poseFree(vehicle,
                pcdnav::algorithm_detail::poseWithGround(cm, {x, from.y, 0.0, 0.0})),
            "旧的五厘米采样点应复现漏过一厘米薄墙的条件");
  }
  require(!pcdnav::algorithm_detail::sweepLineFree(cm, vehicle, from, to, traversal),
          "区间包络必须拒绝采样点之间的一厘米薄墙");
}

void testRotatingCornerBetweenCurveSamplesIsRejected() {
  Costmap cm = makeMap(500, 500, 0.01);
  Vehicle vehicle;
  vehicle.length = 2.0;
  vehicle.width = 0.1;
  vehicle.safety_margin = 0.0;
  vehicle.min_turn_radius = 0.5;
  const PathPoint start{2.0, 2.0, 0.0, 0.0};
  cm.lethal[cm.index(205, 201)] = 1;
  VehicleTraversal traversal(cm, false);

  for (int i = 0; i <= 10; ++i) {
    const PathPoint sample = pcdnav::algorithm_detail::poseWithGround(
        cm, pcdnav::algorithm_detail::advanceCurve(start, i * 0.05, 2.0));
    require(traversal.poseFree(vehicle, sample),
            "旧的五厘米圆弧采样点应避开仅在转角中途相交的格子");
  }
  const PathPoint corner_contact = pcdnav::algorithm_detail::poseWithGround(
      cm, pcdnav::algorithm_detail::advanceCurve(start, 0.025, 2.0));
  require(!traversal.poseFree(vehicle, corner_contact),
          "回归障碍必须只与五厘米采样间的旋转角部相交");
  require(!pcdnav::algorithm_detail::sweepCurveFree(
              cm, vehicle, start, 0.5, 2.0, traversal),
          "旋转角点的区间位移界必须拒绝圆弧擦碰");
}

void testAdaptiveSweepEnvelopeKeepsNarrowClearance() {
  Costmap cm = makeMap(100, 200, 0.01);
  Vehicle vehicle;
  vehicle.length = 0.02;
  vehicle.width = 0.02;
  vehicle.safety_margin = 0.0;
  for (int col = 50; col <= 150; ++col) cm.lethal[cm.index(52, col)] = 1;
  VehicleTraversal traversal(cm, false);
  require(pcdnav::algorithm_detail::sweepLineFree(
              cm, vehicle, {0.505, 0.505, 0.0, 0.0},
              {1.505, 0.505, 0.0, 0.0}, traversal),
          "自适应细分应保留车体与相邻墙面有半厘米真实间隙的合法路线");
}

void testSweepEnvelopeUsesHighestPossibleCenterGround() {
  Costmap cm = makeMap(100, 100, 0.01);
  std::fill(cm.ground_z.begin(), cm.ground_z.end(), 0.0);
  Vehicle vehicle;
  vehicle.length = 0.06;
  vehicle.width = 0.01;
  vehicle.height = 1.0;
  vehicle.headroom = 0.0;
  vehicle.safety_margin = 0.0;
  cm.ground_z[cm.index(50, 53)] = 1.0;
  cm.region[cm.index(50, 50)] = 3;
  cm.ceiling_z[cm.index(50, 50)] = 1.5;
  VehicleTraversal traversal(cm, false);
  const double xs[] = {0.505, 0.55, 0.595};
  for (const double x : xs) {
    const PathPoint sample = pcdnav::algorithm_detail::poseWithGround(
        cm, {x, 0.505, 0.0, 0.0});
    require(traversal.poseFree(vehicle, sample),
            "原有离散样本位于低地面且满足局部净空");
  }
  const PathPoint high_ground_pose = pcdnav::algorithm_detail::poseWithGround(
      cm, {0.535, 0.505, 0.0, 0.0});
  require(!traversal.poseFree(vehicle, high_ground_pose),
          "高地面上的车顶应与相邻低净空格冲突");
  require(!pcdnav::algorithm_detail::sweepLineFree(
              cm, vehicle, {xs[0], 0.505, 0.0, 0.0},
              {xs[2], 0.505, 0.0, 0.0}, traversal),
          "中心运动范围内最高地面必须参与净空区间认证");
}

void testSweptLowContactFlagTracksActualFootprint() {
  const auto initialize_low_layers = [](Costmap& cm) {
    const size_t count = cm.region.size();
    cm.layer_mask.assign(count, 0);
    cm.unclassified.assign(count, 0);
    cm.non_low_ceiling_z = cm.ceiling_z;
  };
  const auto mark_low = [](Costmap& cm, int row, int col) {
    const int id = cm.index(row, col);
    cm.region[id] = 2;
    cm.lethal[id] = 1;
    cm.layer_mask[id] = 1U << 2;
    cm.cost[id] = 100.0;
  };

  Vehicle vehicle;
  vehicle.length = 0.02;
  vehicle.width = 0.02;
  vehicle.height = 0.1;
  vehicle.headroom = 0.0;
  vehicle.safety_margin = 0.0;
  PlannerOptions options;
  options.planner = "hybrid";
  options.low_obstacle_policy = pcdnav::LowObstaclePolicy::Allow;
  options.max_expansions = 50000;
  options.time_limit_s = 3.0;
  options.snap_distance = 0.0;
  options.step_size = 0.35;
  options.smooth = false;
  const std::vector<PathPoint> points{{0.205, 0.305, 0.0, 0.0},
                                      {1.255, 0.305, 0.0, 0.0}};

  Costmap crossing = makeMap(100, 200, 0.01);
  initialize_low_layers(crossing);
  for (int row = 0; row < crossing.rows; ++row) {
    mark_low(crossing, row, 22);
  }
  VehicleTraversal allow_crossing(crossing, true);
  for (int i = 0; i <= 21; ++i) {
    const double x = points.front().x + 0.05 * i;
    require(allow_crossing.poseFree(
                vehicle, pcdnav::algorithm_detail::poseWithGround(
                             crossing, {x, points.front().y, 0.0, 0.0})),
            "旧五厘米样本应全部错过一厘米低障，复现触及标志漏报条件");
  }
  double contact_fraction = 0.0;
  require(allow_crossing.poseFree(
              vehicle, pcdnav::algorithm_detail::poseWithGround(
                           crossing, {0.225, 0.305, 0.0, 0.0}),
              nullptr, &contact_fraction) && contact_fraction > 0.0,
          "回归低障必须与区间内的原车体足迹实际相交");
  bool touched = false;
  const double exposure = pcdnav::algorithm_detail::pathLowExposure(
      crossing, vehicle, points, allow_crossing, false, touched);
  require(std::isfinite(exposure) && exposure == 0.0 && touched,
          "五厘米积分样本可保持零分，但区间实际碰到薄低障必须标记触及");
  const auto crossing_plan = pcdnav::planWaypoints(crossing, vehicle, points, options);
  require(crossing_plan.success && crossing_plan.path.size() == 4 &&
              crossing_plan.low_obstacle_used,
          "Allow 路线实际穿过采样间薄低障时公开结果必须报告使用了低障");

  Costmap neighbor = makeMap(100, 200, 0.01);
  initialize_low_layers(neighbor);
  for (int col = 20; col <= 126; ++col) mark_low(neighbor, 32, col);
  VehicleTraversal allow_neighbor(neighbor, true);
  touched = false;
  const double neighbor_exposure = pcdnav::algorithm_detail::pathLowExposure(
      neighbor, vehicle, points, allow_neighbor, false, touched);
  require(std::isfinite(neighbor_exposure) && !touched,
          "只被保守包络触及、车体实际保留五毫米间隙的低障不得误报");
  const auto neighbor_plan = pcdnav::planWaypoints(neighbor, vehicle, points, options);
  require(neighbor_plan.success && !neighbor_plan.low_obstacle_used,
          "公开路线未实际经过相邻低障时不得设置低障使用标志");
}

void testAutoGoalsRejectsNarrowLargestComponent() {
  Costmap cm = makeMap(100, 100, 0.2);
  std::fill(cm.region.begin(), cm.region.end(), 1);
  std::fill(cm.lethal.begin(), cm.lethal.end(), 1);
  // 上半区是很长的单格蛇形通道，单格连通域最大但任何整车都无法进入。
  for (int row = 0; row < 60; row += 2) {
    for (int col = 0; col < cm.cols; ++col) {
      cm.region[cm.index(row, col)] = 0;
      cm.lethal[cm.index(row, col)] = 0;
    }
    if (row + 1 < 60) {
      const int col = ((row / 2) % 2 == 0) ? cm.cols - 1 : 0;
      cm.region[cm.index(row + 1, col)] = 0;
      cm.lethal[cm.index(row + 1, col)] = 0;
    }
  }
  // 下半区较小但足够宽阔，自动选点必须从这里生成端点。
  for (int row = 70; row < 95; ++row) {
    for (int col = 10; col < 35; ++col) {
      cm.region[cm.index(row, col)] = 0;
      cm.lethal[cm.index(row, col)] = 0;
    }
  }
  Vehicle vehicle;
  vehicle.length = 2.0;
  vehicle.width = 1.0;
  vehicle.safety_margin = 0.2;
  PathPoint start;
  PathPoint goal;
  require(pcdnav::autoGoals(cm, vehicle, start, goal),
          "较小的车辆可容纳区域应能生成自动端点");
  require(start.y > 13.0 && goal.y > 13.0,
          "自动端点不得落入单格最大连通通道");
  const double yaw = std::atan2(goal.y - start.y, goal.x - start.x);
  PathPoint checked_start = start;
  PathPoint checked_goal = goal;
  checked_start.yaw = yaw;
  checked_goal.yaw = yaw;
  require(pcdnav::isPoseFree(cm, vehicle, checked_start) &&
              pcdnav::isPoseFree(cm, vehicle, checked_goal),
          "自动端点按最终连线航向必须通过车辆足迹和净空检查");
  Vehicle invalid = vehicle;
  invalid.safety_margin = -0.1;
  require(!pcdnav::autoGoals(cm, invalid, start, goal),
          "非法车辆安全余量不得被自动选点掩盖");
}

void testHybridCurvatureAndWaypoints() {
  Costmap cm = makeMap(100, 100, 0.2);
  Vehicle vehicle;
  vehicle.length = 1.0;
  vehicle.width = 0.6;
  vehicle.safety_margin = 0.05;
  vehicle.min_turn_radius = 1.0;
  PlannerOptions options;
  options.step_size = 0.25;
  options.heading_bins = 32;
  options.max_expansions = 100000;
  options.time_limit_s = 3.0;
  options.snap_distance = 0.5;
  options.smooth = true;
  const auto plan = pcdnav::planWaypoints(
      cm, vehicle, {{2.0, 2.0, 0.0, 0.0}, {5.0, 4.0, 0.0, 0.0},
                    {9.0, 7.0, 0.0, 0.0}},
      options);
  require(plan.success, "开放地图上的多中间点 Hybrid 路径应成功");
  require(!plan.fallback, "开放地图不应退回栅格参考路径");
  require(plan.waypoints.size() == 3, "所有有效路径点必须返回");
  require(plan.path.size() > 3, "Hybrid 路径点数量不足");
  bool turned = false;
  for (size_t i = 0; i < plan.path.size(); ++i) {
    require(pcdnav::isPoseFree(cm, vehicle, plan.path[i]), "Hybrid 路径不得碰撞");
    if (i > 0 && std::abs(plan.path[i].yaw - plan.path[i - 1].yaw) > 1e-3) {
      turned = true;
    }
  }
  require(turned, "曲率运动原语应产生航向变化");
}

void testExplicitGoalYaw() {
  Costmap cm = makeMap(60, 60, 0.2);
  Vehicle vehicle;
  vehicle.length = 1.0;
  vehicle.width = 0.6;
  vehicle.safety_margin = 0.05;
  vehicle.min_turn_radius = 1.0;
  PlannerOptions options;
  options.step_size = 0.25;
  options.heading_bins = 32;
  options.max_expansions = 100000;
  options.time_limit_s = 3.0;
  options.snap_distance = 0.5;
  const double goal_yaw = 1.57079632679489661923;
  const auto plan = pcdnav::planWaypoints(
      cm, vehicle, {{2.0, 2.0, 0.0, 0.0}, {3.0, 3.0, goal_yaw, 0.0}}, options);
  require(plan.success && !plan.fallback, "开放地图上的显式终点航向应由 Hybrid 路径满足");
  const double yaw_error = std::atan2(std::sin(plan.path.back().yaw - goal_yaw),
                                      std::cos(plan.path.back().yaw - goal_yaw));
  require(std::abs(yaw_error) <= 2.0 * 3.14159265358979323846 / options.heading_bins +
                                   1e-9,
          "显式终点航向未落入一个航向栅格的容差内");
}

void testFallbackIsClearlyMarked() {
  Costmap cm = makeMap();
  Vehicle vehicle;
  vehicle.length = 1.0;
  vehicle.width = 0.6;
  vehicle.safety_margin = 0.05;
  PlannerOptions options;
  options.max_expansions = 0;
  options.snap_distance = 0.5;
  const auto plan = pcdnav::planWaypoints(
      cm, vehicle, {{2.0, 2.0, 0.0, 0.0}, {8.0, 2.0, 0.0, 0.0}}, options);
  require(plan.success && plan.fallback, "Hybrid 预算耗尽时应返回明确标记的参考路径");
  require(plan.message.find("参考路径") != std::string::npos,
          "参考路径消息必须明确说明降级");
}

void testReferenceFallbackRespectsSnapDistance() {
  Costmap cm = makeMap();
  Vehicle vehicle;
  vehicle.length = 1.0;
  vehicle.width = 0.6;
  vehicle.safety_margin = 0.05;
  PlannerOptions options;
  options.max_expansions = 0;
  options.snap_distance = 0.1;
  for (const auto& center : {std::pair<double, double>{2.1, 2.1},
                             std::pair<double, double>{4.1, 2.1}}) {
    int row = 0;
    int col = 0;
    cm.worldToCell(center.first, center.second, row, col);
    for (int dr = -2; dr <= 2; ++dr) {
      for (int dc = -2; dc <= 2; ++dc) {
        if (cm.inBounds(row + dr, col + dc)) cm.inflated[cm.index(row + dr, col + dc)] = 1;
      }
    }
  }
  const auto plan = pcdnav::planWaypoints(
      cm, vehicle, {{2.1, 2.1, 0.0, 0.0}, {4.1, 2.1, 0.0, 0.0}}, options);
  require(!plan.success, "栅格参考路径不得越过用户指定的吸附距离重新选点");
  require(plan.path.empty(), "吸附范围外的参考路径不得作为有效结果返回");
}

void testHugeYawTerminates() {
  Costmap cm = makeMap();
  Vehicle vehicle;
  vehicle.length = 1.0;
  vehicle.width = 0.6;
  vehicle.safety_margin = 0.05;
  PlannerOptions options;
  options.max_expansions = 0;
  options.snap_distance = 0.5;
  const auto plan = pcdnav::planWaypoints(
      cm, vehicle, {{2.0, 2.0, 1.0e308, 0.0}, {8.0, 2.0, 0.0, 0.0}}, options);
  require(plan.success && plan.fallback, "极大有限航向必须在有限时间内返回参考路径");
}

void testVehicleReferenceDetoursAroundFootprintConflict() {
  for (const bool low_ceiling : {false, true}) {
    Costmap cm = makeMap(40, 80, 0.2);
    Vehicle vehicle;
    vehicle.length = 0.6;
    vehicle.width = 0.6;
    vehicle.safety_margin = 0.1;
    // 直线中心格空闲，但车侧会碰到邻格缺测或低顶面。必须在搜索时绕行。
    const int obstacle = cm.index(21, 35);
    cm.region[obstacle] = low_ceiling ? 3 : 5;
    if (low_ceiling) cm.ceiling_z[obstacle] = 1.5;
    const auto regions = cm.region;
    const auto ceilings = cm.ceiling_z;
    PlannerOptions options;
    options.max_expansions = 0;
    options.smooth = false;
    const auto plan = pcdnav::planWaypoints(cm, vehicle,
        {{2.1, 4.1, 0.0, 0.0}, {12.1, 4.1, 0.0, 0.0}}, options);
    require(plan.success && plan.fallback, "参考搜索必须绕过整车足迹冲突，不能拒绝第一条中心路线后直接失败");
    require(plan.message.find("不保证") != std::string::npos,
            "整车安全的栅格参考仍须说明不保证转弯半径");
    bool detoured = false;
    for (size_t i = 0; i < plan.path.size(); ++i) {
      require(pcdnav::isPoseFree(cm, vehicle, plan.path[i]), "绕行参考点的整车足迹必须有效");
      detoured = detoured || std::abs(plan.path[i].y - 4.1) > 0.2;
      if (i == 0) continue;
      const auto& from = plan.path[i - 1];
      const auto& to = plan.path[i];
      const double yaw = std::atan2(to.y - from.y, to.x - from.x);
      const int samples = std::max(1, static_cast<int>(std::ceil(
          std::hypot(to.x - from.x, to.y - from.y) / 0.01)));
      for (int sample = 0; sample <= samples; ++sample) {
        const double t = static_cast<double>(sample) / samples;
        require(pcdnav::isPoseFree(cm, vehicle,
            {from.x + t * (to.x - from.x), from.y + t * (to.y - from.y), yaw, 0.0}),
            "绕行参考段的连续扫掠必须避开缺测和净空不足格");
      }
    }
    require(detoured, "整车路线应离开会擦碰的中心直线");
    require(cm.region == regions && cm.ceiling_z == ceilings,
            "绕行不得删除未知格或抬高真实顶面");
  }
}

void testBlockedRouteKeepsValidEndpointsAndReason() {
  Costmap cm = makeMap(40, 80, 0.2);
  for (int row = 0; row < cm.rows; ++row) cm.lethal[cm.index(row, 35)] = 1;
  Vehicle vehicle;
  vehicle.length = 0.6;
  vehicle.width = 0.6;
  vehicle.safety_margin = 0.1;
  PlannerOptions options;
  options.max_expansions = 1;
  const auto plan = pcdnav::planWaypoints(cm, vehicle,
      {{2.1, 4.1, 0.0, 0.0}, {12.1, 4.1, 0.0, 0.0}}, options);
  require(!plan.success && plan.path.empty() && plan.failed_segment == 0 &&
              plan.failed_waypoint == -1 && plan.checks.size() == 2 &&
              plan.checks[0].valid && plan.checks[1].valid,
          "道路被整面墙隔断时必须失败，并保留两端可放车的准确预检结果");
  require(plan.message.find("Hybrid") != std::string::npos &&
              plan.message.find("栅格") != std::string::npos,
          "路段失败应分别说明曲率搜索和栅格参考搜索原因");
}

void testAutomaticHeadingPrecheck() {
  Costmap cm = makeMap();
  for (int row = 0; row < cm.rows; ++row) {
    for (int col = 0; col < cm.cols; ++col) {
      if (col < 26 || col > 33) cm.lethal[cm.index(row, col)] = 1;
    }
  }
  const auto original_lethal = cm.lethal;
  Vehicle vehicle;
  PlannerOptions options;
  const auto automatic = pcdnav::checkWaypoints(
      cm, vehicle, {{6.0, 6.0, pcdnav::missingHeight, 0.0}}, options);
  require(automatic.size() == 1 && automatic[0].valid &&
              !automatic[0].requested_valid && !automatic[0].explicit_yaw,
          "无航向的单点必须搜索整车可放置朝向，不能被默认水平朝向误拒绝");
  require(std::hypot(automatic[0].accepted.x - 6.0,
                     automatic[0].accepted.y - 6.0) < 1e-9,
          "原地调整朝向即可放车时不得先吸附平移");
  require(!automatic[0].blocked_cells.empty() &&
              pcdnav::isPoseFree(cm, vehicle, automatic[0].accepted),
          "预检应返回原始足迹冲突格，候选须通过同一整车碰撞检查");
  const auto fixed = pcdnav::checkWaypoints(
      cm, vehicle, {{6.0, 6.0, 0.0, 0.0}}, options);
  require(!fixed[0].valid && fixed[0].explicit_yaw,
          "显式水平朝向不得自动旋转后穿过窄走廊");
  const auto all = pcdnav::checkWaypoints(
      cm, vehicle, {{1.0, 6.0, pcdnav::missingHeight, 0.0},
                    {6.0, 6.0, pcdnav::missingHeight, 0.0}}, options);
  require(all.size() == 2 && !all[0].valid && all[1].valid,
          "前点失败后仍须完成全部点预检，且不得越过两米吸附上限");
  const auto plan = pcdnav::planWaypoints(
      cm, vehicle, {{1.0, 6.0, pcdnav::missingHeight, 0.0},
                    {6.0, 6.0, pcdnav::missingHeight, 0.0}}, options);
  require(!plan.success && plan.failed_waypoint == 0 && plan.checks.size() == 2 &&
              plan.path.empty() && plan.message.find("起点") != std::string::npos,
          "规划失败应准确标记点名并保留全部预检诊断");
  require(cm.lethal == original_lethal, "航向搜索不得移除地图障碍");
}

void testAutomaticGoalKeepsFreeHeading() {
  Costmap cm = makeMap();
  Vehicle vehicle;
  vehicle.length = 1.0;
  vehicle.width = 0.6;
  vehicle.safety_margin = 0.05;
  vehicle.min_turn_radius = 1.0;
  PlannerOptions options;
  options.step_size = 0.25;
  options.snap_distance = 0.5;
  const auto plan = pcdnav::planWaypoints(
      cm, vehicle, {{2.0, 2.0, 0.0, 0.0},
                    {3.0, 3.0, pcdnav::missingHeight, 0.0}}, options);
  require(plan.success && !plan.fallback, "未指定终点朝向的曲率路径应成功");
  const auto& reached = plan.path.back();
  const auto& reported = plan.waypoints.back();
  require(!plan.checks.back().explicit_yaw &&
              std::hypot(reached.x - reported.x, reached.y - reported.y) <= options.goal_tolerance &&
              reported.x == plan.checks.back().accepted.x &&
              reported.yaw == plan.checks.back().accepted.yaw &&
              pcdnav::isPoseFree(cm, vehicle, reached),
          "自动航向目标须保留吸附点语义，路径按位置容差到达且保持整车安全");
}

Costmap lowBarrierMap(int last_row = 39) {
  auto map = makeMap(40, 65, .2);
  map.layer_mask.assign(map.region.size(), 1);
  map.unclassified.assign(map.region.size(), 0);
  map.non_low_ceiling_z = map.ceiling_z;
  for (int row = 0; row <= last_row; ++row) {
    const int id = map.index(row, 30);
    map.layer_mask[id] = 1U << 2;
    map.region[id] = 2;
    map.lethal[id] = 1;
    map.cost[id] = 100;
    map.ceiling_z[id] = map.ground_z[id] + .2;
  }
  return map;
}

Vehicle lowTestVehicle() {
  Vehicle vehicle;
  vehicle.length = .6;vehicle.width = .4;vehicle.safety_margin = 0;
  vehicle.min_turn_radius = .6;
  return vehicle;
}

void testLowBarrierConditionalRoute() {
  const auto map = lowBarrierMap();
  const auto original_layers = map.layer_mask;
  const auto original_lethal = map.lethal;
  const auto vehicle = lowTestVehicle();
  PlannerOptions options;
  options.max_expansions = 150000;options.time_limit_s = 4;
  options.snap_distance = 0;
  const std::vector<PathPoint> points{{2.1, 4.1, 0, 0}, {10.1, 4.1, 0, 0}};
  const auto plan = pcdnav::planWaypoints(map, vehicle, points, options);
  require(plan.success && !plan.fallback && plan.low_obstacle_used && plan.low_obstacle_relaxed,
          "低障唯一路应在优先搜索耗尽后生成条件通行的曲率路线");
  require(!plan.preference_message.empty(), "条件通行须保留优先搜索原因");
  options.low_obstacle_policy = pcdnav::LowObstaclePolicy::Forbid;
  const auto forbidden = pcdnav::planWaypoints(map, vehicle, points, options);
  require(!forbidden.success && !forbidden.low_obstacle_relaxed && !forbidden.low_obstacle_used,
          "条件规划不得污染同图后续禁止低障策略");
  options.low_obstacle_policy = pcdnav::LowObstaclePolicy::Allow;
  const auto allowed = pcdnav::planWaypoints(map, vehicle, points, options);
  require(allowed.success && allowed.low_obstacle_used && allowed.low_obstacle_relaxed,
          "显式允许低障的策略必须执行实际搜索");
  require(map.layer_mask == original_layers && map.lethal == original_lethal,
          "规划不能通过删除地图低障层或lethal标记实现通行");
  options.low_obstacle_policy = pcdnav::LowObstaclePolicy::PreferAvoid;
  const auto multi = pcdnav::planWaypoints(map, vehicle,
      {{2.1, 4.1, 0, 0}, {4.1, 4.1, 0, 0}, {8.1, 4.1, 0, 0}, {10.1, 4.1, 0, 0}}, options);
  require(multi.success && !multi.fallback && multi.low_obstacle_used && multi.checks.size() == 4,
          "多段路径与平滑必须保持低障条件通行并保留全部路径点诊断");
}

void testLowDetourPriorityAndBudget() {
  const auto vehicle = lowTestVehicle();
  const auto map = lowBarrierMap(26);
  PlannerOptions options;options.planner = "grid";options.snap_distance = 0;
  const std::vector<PathPoint> points{{2.1, 4.1, 0, 0}, {10.1, 4.1, 0, 0}};
  const auto detour = pcdnav::planWaypoints(map, vehicle, points, options);
  require(detour.success && detour.fallback && !detour.low_obstacle_relaxed && !detour.low_obstacle_used,
          "存在普通绕行时不得选择更短低障捷径，参考路径仍明确标记");
  bool went_around = false;
  for (const auto& pose : detour.path) {
    went_around = went_around || pose.y > 5.6;
    require(pcdnav::isPoseFree(map, vehicle, pose), "优先路线不得擦碰低障");
  }
  require(went_around, "优先路线应绕过低障条带尽头");
  options.planner = "hybrid";options.time_limit_s = 1e-12;
  const auto limited = pcdnav::planWaypoints(lowBarrierMap(), vehicle, points, options);
  require(!limited.success && !limited.low_obstacle_relaxed && !limited.preference_message.empty(),
          "优先搜索预算截止不能冒称无普通路线并自动放行低障");
  options.time_limit_s = 2;options.max_expansions = 1;
  const auto hybrid_limited = pcdnav::planWaypoints(lowBarrierMap(), vehicle, points, options);
  require(!hybrid_limited.success && !hybrid_limited.low_obstacle_relaxed,
          "曲率搜索预算截止时，即使栅格参考耗尽，也不能认定普通曲率路线不存在");
}

void testLowPoseHardLayersAndClearance() {
  auto map = lowBarrierMap();
  const auto vehicle = lowTestVehicle();
  PlannerOptions options;options.snap_distance = 0;
  const PathPoint pose{6.1, 4.1, 0, 0};
  const auto check = [&]() { return pcdnav::checkWaypoints(map, vehicle, {pose}, options).front(); };
  require(check().valid && check().low_obstacle_required,
          "低障上的有效端点应明确显示条件可放置");
  require(!pcdnav::isPoseFree(map, vehicle, pose), "旧普通足迹接口应保留避让低障语义");
  options.low_obstacle_policy = pcdnav::LowObstaclePolicy::Allow;
  const int id = map.index(20, 30);
  for (const uint8_t hard : {uint8_t{2}, uint8_t{32}, uint8_t{64}, uint8_t{128}}) {
    map.layer_mask[id] = 4 | hard;
    require(!check().valid, "低障同格的车体、未知、地形或待定层必须继续阻挡");
  }
  map.layer_mask[id] = 4 | 8;
  map.non_low_ceiling_z[id] = map.ground_z[id] + vehicle.lethalHeight() + .1;
  require(check().valid, "高空满足净空时可以与可通行低障共存");
  map.non_low_ceiling_z[id] -= .2;
  require(!check().valid, "高空低于当前车顶余量时必须阻挡低障通行");
  for (double ceiling : {pcdnav::missingHeight, -std::numeric_limits<double>::infinity()}) {
    map.non_low_ceiling_z[id] = ceiling;
    require(!check().valid, "未知或负无穷净空不可放行低障");
  }
  map.non_low_ceiling_z[id] = std::numeric_limits<double>::infinity();
  map.unclassified[id] = 1;
  require(!check().valid, "实体待定标记不能被开放净空覆盖");
  map.unclassified[id] = 0;
  map.non_low_ceiling_z.clear();
  require(!check().valid, "缺少条件净空数组的旧地图不得放行低障");
  map = lowBarrierMap();map.layer_mask.clear();
  require(!check().valid, "缺少共存图层证据时不能仅凭主类别放行低障");
  map = lowBarrierMap();options.low_obstacle_policy = pcdnav::LowObstaclePolicy::PreferAvoid;
  const std::vector<PathPoint> partial{{-100, -100, 0, 0}, pose};
  const auto preview = pcdnav::checkWaypoints(map, vehicle, partial, options);
  const auto failed = pcdnav::planWaypoints(map, vehicle, partial, options);
  require(!failed.success && failed.failed_waypoint == 0 && failed.checks.size() == 2 &&
              preview[1].valid && preview[1].low_obstacle_required &&
              failed.checks[1].valid && failed.checks[1].low_obstacle_required,
          "前点硬失败后，规划结果仍须保留后续低障条件点的完整预检状态");
}

void testLowSideFootprintExposure() {
  const auto map = lowBarrierMap();
  const auto vehicle = lowTestVehicle();
  PlannerOptions options;options.snap_distance = 0;
  const double yaw = 1.5707963267948966;
  const std::vector<PathPoint> points{{5.9, 2.1, yaw, 0}, {5.9, 6.1, yaw, 0}};
  const auto plan = pcdnav::planWaypoints(map, vehicle, points, options);
  require(plan.success && !plan.fallback && plan.low_obstacle_used &&
              plan.checks.front().low_obstacle_required && plan.checks.back().low_obstacle_required,
          "车中心在空闲格但侧面经过低障时，预检和最终路线均须标记条件通行");
  require(std::hypot(plan.checks.back().accepted.x - points.back().x,
                     plan.checks.back().accepted.y - points.back().y) < 1e-9 &&
              std::hypot(plan.path.back().x - points.back().x,
                         plan.path.back().y - points.back().y) <= options.goal_tolerance,
          "条件端点必须保持各自坐标，不能将终点替换为首个条件候选");
  auto all_low = lowBarrierMap();
  for (size_t i = 0; i < all_low.region.size(); ++i) {
    all_low.region[i] = 2;all_low.layer_mask[i] = 4;all_low.lethal[i] = 1;
    all_low.ceiling_z[i] = all_low.ground_z[i] + .2;all_low.cost[i] = 100;
  }
  PathPoint start, goal;
  require(pcdnav::autoGoals(all_low, vehicle, start, goal),
          "没有普通演示区域时，自动选点也应检查具备可靠地面和净空的低障区域");
}

void testLowExposureUsesHybridArc() {
  auto map = makeMap(120, 120, .05);
  const size_t count = map.region.size();
  map.layer_mask.assign(count, 0);
  map.non_low_ceiling_z = map.ceiling_z;

  Vehicle vehicle;
  vehicle.length = .04;
  vehicle.width = .04;
  vehicle.safety_margin = 0;
  vehicle.height = .05;
  vehicle.headroom = 0;
  vehicle.min_turn_radius = 1.0;

  const double start_x = 3.025, start_y = 3.025;
  const double goal_x = 4.025, goal_y = 4.025;
  const double arc_angle = 3.14159265358979323846 / 8.0;
  const double low_x = start_x + std::sin(arc_angle);
  const double low_y = goal_y - std::cos(arc_angle);
  int row = 0, col = 0;
  map.worldToCell(low_x, low_y, row, col);
  const int low_id = map.index(row, col);
  map.layer_mask[low_id] = 1U << 2;
  map.region[low_id] = 2;
  map.lethal[low_id] = 1;
  map.ceiling_z[low_id] = map.ground_z[low_id] + .02;

  PlannerOptions options;
  options.low_obstacle_policy = pcdnav::LowObstaclePolicy::Allow;
  options.heading_bins = 8;
  options.step_size = .05;
  options.goal_tolerance = .03;
  options.snap_distance = 0;
  options.time_limit_s = 3;
  options.max_expansions = 150000;
  options.smooth = true;
  const auto plan = pcdnav::planWaypoints(map, vehicle,
      {{start_x, start_y, 0, 0},
       {goal_x, goal_y, 3.14159265358979323846 / 2.0, 0}}, options);
  require(plan.success && !plan.fallback && plan.low_obstacle_used &&
              plan.low_obstacle_relaxed,
          "Hybrid 最终路径必须按实际圆弧计入只与圆弧相交的低障");
  require(plan.path.size() == 2,
          "圆弧平滑应将四分之一圆保留为起终点之间的一段曲率路径");
}

void runTest(const char* name, void (*test)()) {
  std::cerr << "[开始] " << name << '\n';
  test();
  std::cerr << "[通过] " << name << '\n';
}

}  // namespace

int main() {
  try {
    runTest("足迹和净空", testPoseFootprintAndClearance);
    runTest("旋转足迹角部和超界坐标", testRotatedFootprintCornerAndFarCoordinate);
    runTest("直线采样间薄墙", testThinWallBetweenLineSamplesIsRejected);
    runTest("圆弧采样间旋转角点", testRotatingCornerBetweenCurveSamplesIsRejected);
    runTest("自适应包络保留窄净空", testAdaptiveSweepEnvelopeKeepsNarrowClearance);
    runTest("区间最高地面净空认证", testSweepEnvelopeUsesHighestPossibleCenterGround);
    runTest("扫掠低障触及标志精确性", testSweptLowContactFlagTracksActualFootprint);
    runTest("栅格路径", testGridPathCarriesGroundAndYaw);
    runTest("自动目标", testAutoGoalsUsesLargestComponent);
    runTest("自动目标避开窄通道", testAutoGoalsRejectsNarrowLargestComponent);
    runTest("Hybrid 多经由点", testHybridCurvatureAndWaypoints);
    runTest("显式终点航向", testExplicitGoalYaw);
    runTest("参考路径回退", testFallbackIsClearlyMarked);
    runTest("参考路径吸附距离", testReferenceFallbackRespectsSnapDistance);
    runTest("极大航向", testHugeYawTerminates);
    runTest("参考搜索绕开整车足迹与净空冲突", testVehicleReferenceDetoursAroundFootprintConflict);
    runTest("隔断道路保留端点预检与具体失败原因", testBlockedRouteKeepsValidEndpointsAndReason);
    runTest("自动航向与全部路径点预检", testAutomaticHeadingPrecheck);
    runTest("自动目标保留自由航向", testAutomaticGoalKeepsFreeHeading);
    runTest("低障唯一通道、多段平滑与策略隔离", testLowBarrierConditionalRoute);
    runTest("低障绕行优先与预算门禁", testLowDetourPriorityAndBudget);
    runTest("低障端点、共存硬层与独立净空", testLowPoseHardLayersAndClearance);
    runTest("车侧低障暴露标记", testLowSideFootprintExposure);
    runTest("Hybrid 圆弧低障暴露统计", testLowExposureUsesHybridArc);
  } catch (const std::exception& error) {
    std::cerr << "[失败] " << error.what() << '\n';
    return 1;
  }
  return 0;
}
