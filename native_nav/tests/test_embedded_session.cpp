#include "pcdnav/controllers/embedded_session.hpp"

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <future>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

namespace {

void require(bool condition, const std::string& message) {
  if (!condition) throw std::runtime_error(message);
}

struct FrameSnapshot {
  pcdnav::EmbeddedStage stage;
  std::uint8_t region_mask;
  std::uint8_t overlay_mask;
  int width;
  int height;
  int point_size;
  bool focus_enabled;
  double focus_x;
  double focus_y;
  pcdnav::EmbeddedCameraAction camera_action;
  std::string route_status;
  std::size_t path_size;
  double vehicle_length;
  bool reset_camera;
};

pcdnav::Costmap makeMap(bool blocked) {
  pcdnav::Costmap map;
  map.rows = 100;
  map.cols = 100;
  map.resolution = 0.2;
  const auto count = static_cast<std::size_t>(map.rows) * map.cols;
  map.region.assign(count, blocked ? 1 : 0);
  map.lethal.assign(count, blocked ? 1 : 0);
  map.inflated.assign(count, 0);
  map.ground_z.assign(count, 0.0);
  map.ceiling_z.assign(count, std::numeric_limits<double>::infinity());
  return map;
}

struct NavigationFixture {
  pcdnav::DebugStages stages;
  pcdnav::GroundResult ground;
  pcdnav::Costmap map;
  std::vector<pcdnav::PathPoint> path;
  pcdnav::PlanResult initial_plan;
  pcdnav::PipelineOptions options;
  pcdnav::PlannerOptions planner;
};

NavigationFixture makeNavigationFixture(bool blocked, bool initial_success,
                                        double base_vehicle_length) {
  NavigationFixture fixture;
  fixture.map = makeMap(blocked);
  fixture.initial_plan.success = initial_success;
  fixture.options.vehicle.length = base_vehicle_length;
  fixture.options.vehicle.width = 0.6;
  fixture.options.vehicle.safety_margin = 0.0;
  fixture.options.vehicle.min_turn_radius = 4.0;
  fixture.planner.max_expansions = 20000;
  fixture.planner.time_limit_s = 1.0;
  return fixture;
}

struct SessionResult {
  std::string output;
  std::vector<FrameSnapshot> frames;
};

struct TemporaryDirectory {
  TemporaryDirectory() {
    const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
    path = std::filesystem::temp_directory_path() /
        ("pcdnav_embedded_session_" + std::to_string(stamp));
    std::filesystem::create_directories(path);
  }
  ~TemporaryDirectory() {
    std::error_code error;
    std::filesystem::remove_all(path, error);
  }
  std::filesystem::path path;
};

struct CurrentDirectoryGuard {
  explicit CurrentDirectoryGuard(const std::filesystem::path& path)
      : original(std::filesystem::current_path()) {
    std::filesystem::current_path(path);
  }
  ~CurrentDirectoryGuard() {
    std::error_code error;
    std::filesystem::current_path(original, error);
  }
  std::filesystem::path original;
};

SessionResult runNavigation(pcdnav::controllers::EmbeddedNavigationSession& session,
                            const std::string& commands) {
  SessionResult result;
  std::istringstream input(commands);
  std::ostringstream output;
  session.run(input, output);
  result.output = output.str();
  return result;
}

void testConcurrentNavigationSessionsKeepTheirOwnState() {
  const auto first_output = std::filesystem::u8path(u8"会话A");
  std::filesystem::create_directories(first_output);
  std::filesystem::create_directories(std::filesystem::u8path(u8"会话B"));
  auto first = makeNavigationFixture(false, true, 0.8);
  auto second = makeNavigationFixture(true, false, 1.1);
  std::vector<FrameSnapshot> first_frames;
  std::vector<FrameSnapshot> second_frames;
  std::uint64_t first_sequence = 100;
  std::uint64_t second_sequence = 7;
  auto first_renderer = [&](const pcdnav::EmbeddedNavigationScene& scene) {
    first_frames.push_back({scene.state.stage, scene.state.region_mask,
        scene.state.overlay_mask, scene.state.width, scene.state.height,
        scene.state.point_size, scene.state.focus_enabled, scene.state.focus_x,
        scene.state.focus_y, scene.state.camera_action, scene.state.route_status,
        scene.path.size(), scene.vehicle.length, scene.state.reset_camera});
    return first_sequence++;
  };
  auto second_renderer = [&](const pcdnav::EmbeddedNavigationScene& scene) {
    second_frames.push_back({scene.state.stage, scene.state.region_mask,
        scene.state.overlay_mask, scene.state.width, scene.state.height,
        scene.state.point_size, scene.state.focus_enabled, scene.state.focus_x,
        scene.state.focus_y, scene.state.camera_action, scene.state.route_status,
        scene.path.size(), scene.vehicle.length, scene.state.reset_camera});
    return second_sequence++;
  };

  pcdnav::controllers::EmbeddedNavigationSession first_session(
      first.stages, first.ground, first.map, first.path, first.initial_plan,
      first.options, first.planner, "会话A", std::filesystem::u8path(u8"会话A/vtk_frame.png").u8string(), first_renderer);
  pcdnav::controllers::EmbeddedNavigationSession second_session(
      second.stages, second.ground, second.map, second.path, second.initial_plan,
      second.options, second.planner, "会话B", std::filesystem::u8path(u8"会话B/vtk_frame.png").u8string(), second_renderer);

  const std::string first_commands =
      "view raw 17 3 800 600 4\n"
      "focus 3 4 10\n"
      "drag rotate 2 3\n"
      "check 101 0.5 0.3 0 4 hybrid 0 1 1 2 2 auto\n"
      "plan 102 0.5 0.3 0 0.4 grid 0 1 2 2 2 auto 6 2 auto\n"
      "view raw 255 0 800 600 21\n"
      "close\n";
  const std::string second_commands =
      "view obstacles 34 12 900 700 2\n"
      "focus 30 40 12\n"
      "check 202 0.7 0.4 0 4 hybrid 0 1 1 2 2 auto\n"
      "close\n";
  auto first_run = std::async(std::launch::async, [&] {
    return runNavigation(first_session, first_commands);
  });
  auto second_run = std::async(std::launch::async, [&] {
    return runNavigation(second_session, second_commands);
  });
  const SessionResult first_result = first_run.get();
  const SessionResult second_result = second_run.get();
  require(std::filesystem::exists(first_output / "path.json"),
          "会话A的规划结果未写入会话独立目录：\n" + first_result.output);

  require(first_result.output.find("@@NAV_RESULT 101 {\"ok\":true") != std::string::npos &&
          first_result.output.find("@@NAV_RESULT 102 {\"ok\":true") != std::string::npos,
          "会话A的导航请求未返回自己的编号和结果");
  const auto planned_frame = first_result.output.find("@@VTK_FRAME 104\n");
  const auto planned_ack = first_result.output.find("@@NAV_RESULT 102 ");
  require(planned_frame != std::string::npos && planned_ack != std::string::npos &&
              planned_frame < planned_ack,
          "规划成功响应必须在规划结果刷新帧之后发送");
  require(first_result.output.find("@@NAV_RESULT 202 ") == std::string::npos &&
          second_result.output.find("@@NAV_RESULT 101 ") == std::string::npos &&
          second_result.output.find("@@NAV_RESULT 102 ") == std::string::npos,
          "并发会话的导航响应串入其他输出流");
  require(second_result.output.find("@@NAV_RESULT 202 {\"ok\":true") != std::string::npos &&
          second_result.output.find("\"valid\":false") != std::string::npos,
          "会话B没有保留自己的阻挡地图结果");
  require(first_result.output.find("@@VTK_ERROR 点大小必须是1到20之间的整数像素值") != std::string::npos,
          "非法显示命令未返回VTK协议错误");
  require(first_result.output.find("@@VTK_FRAME 100") != std::string::npos &&
          first_result.output.find("@@VTK_FRAME 101") != std::string::npos &&
          second_result.output.find("@@VTK_FRAME 7") != std::string::npos,
          "渲染帧响应未留在各自会话输出流");

  require(first_frames.size() == 5 && second_frames.size() == 3,
          "非法命令或导航检查意外触发了场景渲染");
  require(first_frames[0].stage == pcdnav::EmbeddedStage::Costmap &&
          first_frames[1].stage == pcdnav::EmbeddedStage::Raw &&
          first_frames[1].region_mask == 17 && first_frames[1].overlay_mask == 3 &&
          first_frames[1].width == 800 && first_frames[1].height == 600 &&
          first_frames[1].point_size == 4,
          "会话A的阶段或显示配置没有保存在本会话");
  require(first_frames[2].focus_enabled && first_frames[2].focus_x == 3 &&
          first_frames[2].focus_y == 4 &&
          first_frames[3].camera_action == pcdnav::EmbeddedCameraAction::Rotate,
          "会话A的焦点或相机状态没有保存在本会话");
  require(first_frames.back().path_size > 0 && first_frames.back().vehicle_length == 0.5 &&
          first_frames.back().route_status.find("路线") != std::string::npos,
          "会话A规划结果没有更新本会话视图状态");
  require(second_frames[0].stage == pcdnav::EmbeddedStage::Costmap &&
          second_frames[1].stage == pcdnav::EmbeddedStage::Obstacles &&
          second_frames[1].region_mask == 34 && second_frames[1].overlay_mask == 12 &&
          second_frames[1].width == 900 && second_frames[1].height == 700 &&
          second_frames[1].point_size == 2 && second_frames.back().focus_x == 30 &&
          second_frames.back().focus_y == 40 && second_frames.back().vehicle_length == 1.1 &&
          second_frames.back().route_status.find("未生成路线") != std::string::npos,
          "会话A的显示、车辆或路线状态泄漏到会话B");
}

void testCameraActionIsNotReplayedAfterRendererFailure() {
  const auto output_directory = std::filesystem::u8path(u8"相机恢复");
  std::filesystem::create_directories(output_directory);
  auto fixture = makeNavigationFixture(false, true, 0.8);
  std::vector<FrameSnapshot> frames;
  int attempts = 0;
  pcdnav::controllers::EmbeddedNavigationSession session(
      fixture.stages, fixture.ground, fixture.map, fixture.path, fixture.initial_plan,
      fixture.options, fixture.planner, "相机恢复会话",
      std::filesystem::u8path(u8"相机恢复/vtk_frame.png").u8string(),
      [&](const pcdnav::EmbeddedNavigationScene& scene) -> std::uint64_t {
        frames.push_back({scene.state.stage, scene.state.region_mask,
            scene.state.overlay_mask, scene.state.width, scene.state.height,
            scene.state.point_size, scene.state.focus_enabled, scene.state.focus_x,
            scene.state.focus_y, scene.state.camera_action, scene.state.route_status,
            scene.path.size(), scene.vehicle.length, scene.state.reset_camera});
        ++attempts;
        if (attempts == 2) throw std::runtime_error("注入相机绘制异常");
        return static_cast<std::uint64_t>(300 + attempts);
      });
  std::istringstream commands(
      "drag rotate 2 3\n"
      "plan 303 0.5 0.3 0 0.4 grid 0 1 2 2 2 auto 6 2 auto\n"
      "close\n");
  std::ostringstream output;
  session.run(commands, output);
  require(attempts == 3 && frames.size() == 3 &&
              frames[1].camera_action == pcdnav::EmbeddedCameraAction::Rotate &&
              frames[2].camera_action == pcdnav::EmbeddedCameraAction::None &&
              !frames[2].reset_camera &&
              output.str().find("渲染帧失败：注入相机绘制异常") != std::string::npos &&
              output.str().find("@@VTK_FRAME 301") != std::string::npos &&
              output.str().find("@@VTK_FRAME 302") == std::string::npos &&
              output.str().find("@@VTK_FRAME 303") != std::string::npos,
          "相机渲染失败后的一次性动作被后续规划场景重放");
  const auto camera_frame = output.str().find("@@VTK_FRAME 303\n");
  const auto camera_ack = output.str().find("@@NAV_RESULT 303 ");
  require(camera_frame != std::string::npos && camera_ack != std::string::npos &&
              camera_frame < camera_ack,
          "规划刷新帧必须先于规划应答发送");
}

void testSuccessfulPlanAcknowledgesAfterFailedRefresh() {
  std::filesystem::create_directories(std::filesystem::u8path(u8"规划刷新失败"));
  auto fixture = makeNavigationFixture(false, true, 0.8);
  int attempts = 0;
  pcdnav::controllers::EmbeddedNavigationSession session(
      fixture.stages, fixture.ground, fixture.map, fixture.path, fixture.initial_plan,
      fixture.options, fixture.planner, "规划刷新失败会话",
      std::filesystem::u8path(u8"规划刷新失败/vtk_frame.png").u8string(),
      [&](const pcdnav::EmbeddedNavigationScene&) -> std::uint64_t {
        ++attempts;
        if (attempts == 2) throw std::runtime_error("注入规划后渲染异常");
        return static_cast<std::uint64_t>(400 + attempts);
      });
  std::istringstream commands(
      "plan 404 0.5 0.3 0 0.4 grid 0 1 2 2 2 auto 6 2 auto\n"
      "close\n");
  std::ostringstream output;
  session.run(commands, output);
  const auto error = output.str().find("@@VTK_ERROR 规划结果已返回，但刷新内嵌视图失败：注入规划后渲染异常");
  const auto ack = output.str().find("@@NAV_RESULT 404 {\"ok\":true");
  const auto success = output.str().find("\"success\":true", ack);
  require(attempts == 2 && output.str().find("@@VTK_FRAME 401\n") != std::string::npos &&
              error != std::string::npos && ack != std::string::npos && success != std::string::npos &&
              error < ack,
          "规划刷新渲染失败必须先报告VTK错误，随后仍返回成功的规划结果");
}

void testInitialValidationFailuresStayFatalButFrameWriteFailuresAreLocal() {
  auto fixture = makeNavigationFixture(false, true, 0.8);
  pcdnav::controllers::EmbeddedNavigationSession invalid_navigation(
      fixture.stages, fixture.ground, fixture.map, fixture.path, fixture.initial_plan,
      fixture.options, fixture.planner, "初始导航校验失败", "invalid_navigation/vtk_frame.png",
      [](const pcdnav::EmbeddedNavigationScene&) -> std::uint64_t {
        throw std::runtime_error("注入初始导航场景校验异常");
      });
  std::istringstream navigation_commands("close\n");
  std::ostringstream navigation_output;
  bool navigation_threw = false;
  try {
    invalid_navigation.run(navigation_commands, navigation_output);
  } catch (const std::runtime_error&) {
    navigation_threw = true;
  }
  require(navigation_threw && navigation_output.str().empty(),
          "初始导航场景校验异常应向CLI传播，不能伪装为可恢复VTK错误");

  pcdnav::NativeOutput invalid_native;
  invalid_native.backend_id.clear();
  invalid_native.raw.reset();
  pcdnav::controllers::EmbeddedNativeSession invalid_native_session(
      invalid_native, "初始原生校验失败",
      [](const pcdnav::EmbeddedNativeScene& scene) -> std::uint64_t {
        if (scene.output.backend_id.empty() || !scene.output.raw || scene.output.raw->empty()) {
          throw std::runtime_error("原生结果缺少有效后端或点云");
        }
        return 1;
      });
  std::istringstream native_commands("close\n");
  std::ostringstream native_output;
  bool native_threw = false;
  try {
    invalid_native_session.run(native_commands, native_output);
  } catch (const std::runtime_error&) {
    native_threw = true;
  }
  require(native_threw && native_output.str().empty(),
          "初始原生数据校验异常应传播为构建失败，不能继续正常返回");

  pcdnav::controllers::EmbeddedNavigationSession frame_write_failure(
      fixture.stages, fixture.ground, fixture.map, fixture.path, fixture.initial_plan,
      fixture.options, fixture.planner, "初始帧写入失败", "frame_write_failure/vtk_frame.png",
      [](const pcdnav::EmbeddedNavigationScene&) -> std::uint64_t {
        throw pcdnav::EmbeddedViewFrameWriteError("注入PNG帧写入异常");
      });
  std::istringstream frame_commands("close\n");
  std::ostringstream frame_output;
  frame_write_failure.run(frame_commands, frame_output);
  require(frame_output.str().find("@@VTK_ERROR 渲染帧失败：注入PNG帧写入异常") != std::string::npos &&
              frame_output.str().find("@@VTK_FRAME") == std::string::npos,
          "初始PNG帧写入异常应沿旧VTK错误协议返回");
}

void testRendererFailureAndNativeProtocolAreSessionLocal() {
  auto fixture = makeNavigationFixture(false, true, 0.8);
  int attempts = 0;
  pcdnav::controllers::EmbeddedNavigationSession recovery_session(
      fixture.stages, fixture.ground, fixture.map, fixture.path, fixture.initial_plan,
      fixture.options, fixture.planner, "恢复会话", "恢复会话/vtk_frame.png",
      [&](const pcdnav::EmbeddedNavigationScene&) -> std::uint64_t {
        ++attempts;
        if (attempts == 2) throw std::runtime_error("注入单帧异常");
        return static_cast<std::uint64_t>(200 + attempts);
      });
  std::istringstream recovery_commands(
      "view raw 255 0 800 600 3\n"
      "view raw 255 0 800 600 21\n"
      "view raw 255 0 800\n"
      "view raw 255 0 800 600 2\n"
      "close\n");
  std::ostringstream recovery_output;
  recovery_session.run(recovery_commands, recovery_output);
  require(attempts == 3 &&
              recovery_output.str().find("@@VTK_FRAME 201") != std::string::npos &&
              recovery_output.str().find("@@VTK_FRAME 203") != std::string::npos &&
              recovery_output.str().find("@@VTK_FRAME 202") == std::string::npos &&
              recovery_output.str().find("渲染帧失败：注入单帧异常") != std::string::npos &&
              recovery_output.str().find("点大小必须是1到20之间的整数像素值") != std::string::npos &&
              recovery_output.str().find("view 格式应为") != std::string::npos,
          "视图帧失败后非法命令触发了重试，或后续合法视图未恢复");

  pcdnav::NativeOutput native;
  native.backend_id = "grid_map";
  std::vector<FrameSnapshot> frames;
  std::uint64_t sequence = 42;
  pcdnav::controllers::EmbeddedNativeSession native_session(
      native, "原生会话", [&](const pcdnav::EmbeddedNativeScene& scene) {
        frames.push_back({scene.state.stage, scene.state.region_mask,
            scene.state.overlay_mask, scene.state.width, scene.state.height,
            scene.state.point_size, scene.state.focus_enabled, scene.state.focus_x,
            scene.state.focus_y, scene.state.camera_action, {}, 0, 0.0,
            scene.state.reset_camera});
        return sequence++;
      });
  std::istringstream commands(
      "view segmentation 255 3 800 600 1\n"
      "plan 303 0.5 0.3 0 4 hybrid 0 1 2 2 2 auto 6 2 auto\n"
      "close\n");
  std::ostringstream output;
  native_session.run(commands, output);
  require(frames.size() == 1 && frames.front().stage == pcdnav::EmbeddedStage::Terrain,
          "原生会话接受不支持的导航/阶段命令或污染初始视图");
  require(output.str().find("@@VTK_FRAME 42") != std::string::npos &&
          output.str().find("@@NAV_RESULT") == std::string::npos &&
          output.str().find("原生输出仅支持") != std::string::npos,
          "原生视图的限制没有保持为本会话协议错误");
}

}  // namespace

int main() {
  try {
    TemporaryDirectory work;
    CurrentDirectoryGuard current(work.path);
    testConcurrentNavigationSessionsKeepTheirOwnState();
    testCameraActionIsNotReplayedAfterRendererFailure();
    testSuccessfulPlanAcknowledgesAfterFailedRefresh();
    testInitialValidationFailuresStayFatalButFrameWriteFailuresAreLocal();
    testRendererFailureAndNativeProtocolAreSessionLocal();
    std::cout << "内嵌视图协议和会话隔离通过\n";
  } catch (const std::exception& error) {
    std::cerr << "内嵌视图会话回归失败：" << error.what() << '\n';
    return 1;
  }
  return 0;
}
