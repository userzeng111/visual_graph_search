#include "pcdnav/core.hpp"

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
  } catch (const std::exception& error) {
    std::cerr << "[失败] " << error.what() << '\n';
    return 1;
  }
  return 0;
}
