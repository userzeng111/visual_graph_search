#include "pcdnav/controllers/embedded_session.hpp"

#include "pcdnav/algorithms/planning.hpp"
#include "pcdnav/io/embedded_protocol.hpp"
#include "pcdnav/io/ui_export.hpp"

#include <chrono>
#include <filesystem>
#include <istream>
#include <ostream>
#include <stdexcept>
#include <utility>

namespace pcdnav::controllers {
namespace {

void emitNavigationFailure(std::ostream& output, std::uint64_t id,
                           const std::string& message) {
  PlanResult result;
  result.message = message;
  output << "@@NAV_RESULT " << id << " {\"ok\":false,"
         << planResultJson(result).substr(1) << '\n' << std::flush;
}

std::string routeStatus(const PlanResult& plan) {
  std::string status;
  if (plan.low_obstacle_used) {
    status = "路径状态：已条件通行低障；低障优先避让阶段未完成路线";
  } else if (plan.low_obstacle_relaxed && !plan.path.empty()) {
    status = "路径状态：条件通行复核成功，最终路线未经过低障";
  } else if (plan.low_obstacle_relaxed) {
    status = "路径状态：低障优先避让与条件通行阶段均未找到路线";
  } else if (!plan.path.empty()) {
    status = "路径状态：路线已优先避开低障";
  } else if (plan.success) {
    status = "路径状态：尚未请求路径";
  } else {
    status = "路径状态：未生成路线";
  }
  if (!plan.preference_message.empty()) status += "；" + plan.preference_message;
  return status;
}

bool nativeStageSupported(const NativeOutput& output, EmbeddedStage stage,
                          std::string& error) {
  if (stage == EmbeddedStage::Raw || stage == EmbeddedStage::Terrain) return true;
  if (output.backend_id == "csf" &&
      (stage == EmbeddedStage::Segmentation || stage == EmbeddedStage::Ground ||
       stage == EmbeddedStage::Obstacles)) {
    return true;
  }
  if (output.backend_id == "grid_map") {
    error = "grid_map 原生输出只支持 raw 和 terrain 阶段；它没有上游逐点分割结果";
  } else {
    error = "原生输出只支持 raw、terrain，CSF 另支持 segmentation、ground、obstacles";
  }
  return false;
}

bool renderNavigation(EmbeddedViewState& state, const DebugStages& stages,
                      const GroundResult& ground, const Costmap& costmap,
                      const std::vector<PathPoint>& path, const Vehicle& vehicle,
                      const std::string& title, const NavigationSceneRenderer& render,
                      std::ostream& output,
                      bool initial = false,
                      const std::string& failure_prefix = "渲染帧失败：",
                      std::uint64_t vtk_request_id = 0) {
  try {
    const EmbeddedNavigationScene scene{stages, ground, costmap, path, vehicle, state, title};
    io::emitVtkFrame(output, render(scene), vtk_request_id);
    state.rebuild_scene = false;
    state.reset_camera = false;
    state.camera_action = EmbeddedCameraAction::None;
    return true;
  } catch (const EmbeddedViewFrameWriteError& error) {
    state.reset_camera = false;
    state.camera_action = EmbeddedCameraAction::None;
    io::emitEmbeddedError(output, failure_prefix + error.what(), vtk_request_id);
    return false;
  } catch (const std::exception& error) {
    state.reset_camera = false;
    state.camera_action = EmbeddedCameraAction::None;
    if (initial) throw;
    state.rebuild_scene = true;
    io::emitEmbeddedError(output, failure_prefix + error.what(), vtk_request_id);
    return false;
  }
}

bool renderNative(EmbeddedViewState& state, const NativeOutput& native_output,
                  const std::string& title, const NativeSceneRenderer& render,
                  std::ostream& output, bool initial = false,
                  std::uint64_t vtk_request_id = 0) {
  try {
    const EmbeddedNativeScene scene{native_output, state, title};
    io::emitVtkFrame(output, render(scene), vtk_request_id);
    state.rebuild_scene = false;
    state.reset_camera = false;
    state.camera_action = EmbeddedCameraAction::None;
    return true;
  } catch (const EmbeddedViewFrameWriteError& error) {
    state.reset_camera = false;
    state.camera_action = EmbeddedCameraAction::None;
    io::emitEmbeddedError(output, std::string("渲染原生帧失败：") + error.what(), vtk_request_id);
    return false;
  } catch (const std::exception& error) {
    state.reset_camera = false;
    state.camera_action = EmbeddedCameraAction::None;
    if (initial) throw;
    state.rebuild_scene = true;
    io::emitEmbeddedError(output, std::string("渲染原生帧失败：") + error.what(), vtk_request_id);
    return false;
  }
}

bool parseFocus(const io::EmbeddedCommandLine& command, EmbeddedViewState& state,
                std::ostream& output, std::uint64_t vtk_request_id = 0) {
  if (command.arguments.size() != 3) {
    io::emitEmbeddedError(output,
        "focus 格式应为：focus X Y 视野高度；坐标范围为 -1000000 到 1000000，高度为 0.001 到 1000000",
        vtk_request_id);
    return false;
  }
  double x = 0.0;
  double y = 0.0;
  double height = 0.0;
  if (!io::parseEmbeddedNumber(command.arguments[0], -1000000.0, 1000000.0, x) ||
      !io::parseEmbeddedNumber(command.arguments[1], -1000000.0, 1000000.0, y) ||
      !io::parseEmbeddedNumber(command.arguments[2], 1e-3, 1000000.0, height)) {
    io::emitEmbeddedError(output,
        "focus 格式应为：focus X Y 视野高度；坐标范围为 -1000000 到 1000000，高度为 0.001 到 1000000",
        vtk_request_id);
    return false;
  }
  state.focus_enabled = true;
  state.focus_x = x;
  state.focus_y = y;
  state.focus_height = height;
  state.rebuild_scene = true;
  state.reset_camera = false;
  state.camera_action = EmbeddedCameraAction::None;
  return true;
}

bool parseView(const io::EmbeddedCommandLine& command, EmbeddedViewState& state,
               const std::function<bool(EmbeddedStage, std::string&)>& supported,
               std::ostream& output, std::uint64_t vtk_request_id = 0) {
  const auto& args = command.arguments;
  if (args.size() < 5) {
    io::emitEmbeddedError(output,
        "view 格式应为：view 阶段 0-255区域掩码 0-63叠加掩码 宽 高 [点大小1-20整数像素]",
        vtk_request_id);
    return false;
  }
  EmbeddedStage stage{};
  int region_mask = 0;
  int overlay_mask = 0;
  int width = 0;
  int height = 0;
  int point_size = 1;
  if (args.size() >= 6 && !io::parseEmbeddedInteger(args[5], 1, 20, point_size)) {
    io::emitEmbeddedError(output, "点大小必须是1到20之间的整数像素值", vtk_request_id);
    return false;
  }
  if (args.size() > 6) {
    io::emitEmbeddedError(output, "view 命令参数过多", vtk_request_id);
    return false;
  }
  if (!io::parseEmbeddedStage(args[0], stage) ||
      !io::parseEmbeddedInteger(args[1], 0, 255, region_mask) ||
      !io::parseEmbeddedInteger(args[2], 0, 63, overlay_mask) ||
      !io::parseEmbeddedInteger(args[3], 320, 1920, width) ||
      !io::parseEmbeddedInteger(args[4], 240, 1080, height)) {
    io::emitEmbeddedError(output,
        "view 格式应为：view 阶段 0-255区域掩码 0-63叠加掩码 宽 高 [点大小1-20整数像素]",
        vtk_request_id);
    return false;
  }
  std::string error;
  if (!supported(stage, error)) {
    io::emitEmbeddedError(output, error.empty() ? "当前视图不支持该阶段" : error, vtk_request_id);
    return false;
  }

  const bool stage_changed = state.stage != stage;
  state.stage = stage;
  state.region_mask = static_cast<std::uint8_t>(region_mask);
  state.overlay_mask = static_cast<std::uint8_t>(overlay_mask);
  state.width = width;
  state.height = height;
  state.point_size = point_size;
  state.rebuild_scene = true;
  state.reset_camera = stage_changed;
  state.camera_action = EmbeddedCameraAction::None;
  return true;
}

bool parseCameraCommand(const io::EmbeddedCommandLine& command, EmbeddedViewState& state,
                        std::ostream& output, std::uint64_t vtk_request_id = 0) {
  const auto& args = command.arguments;
  if (command.verb == "reset") {
    if (!args.empty()) {
      io::emitEmbeddedError(output, "reset 不接受参数", vtk_request_id);
      return false;
    }
    state.focus_enabled = false;
    state.rebuild_scene = true;
    state.reset_camera = true;
    state.camera_action = EmbeddedCameraAction::Reset;
    return true;
  }

  double dx = 0.0;
  double dy = 0.0;
  if (command.verb == "drag") {
    if (args.size() != 3 ||
        !io::parseEmbeddedNumber(args.size() > 1 ? args[1] : "", -1000.0, 1000.0, dx) ||
        !io::parseEmbeddedNumber(args.size() > 2 ? args[2] : "", -1000.0, 1000.0, dy)) {
      io::emitEmbeddedError(output, "drag 格式应为：drag rotate|pan|zoom dx dy，数值范围为 -1000 到 1000",
                            vtk_request_id);
      return false;
    }
    if (args[0] == "rotate") state.camera_action = EmbeddedCameraAction::Rotate;
    else if (args[0] == "pan") state.camera_action = EmbeddedCameraAction::Pan;
    else if (args[0] == "zoom") state.camera_action = EmbeddedCameraAction::Zoom;
    else {
      io::emitEmbeddedError(output, "drag 模式只能是 rotate、pan 或 zoom", vtk_request_id);
      return false;
    }
  } else {
    if (args.size() != 1 ||
        !io::parseEmbeddedNumber(args.empty() ? "" : args[0], -1000.0, 1000.0, dy)) {
      io::emitEmbeddedError(output, "wheel 格式应为：wheel deltaY，范围为 -1000 到 1000", vtk_request_id);
      return false;
    }
    state.camera_action = EmbeddedCameraAction::Wheel;
    dx = 0.0;
  }

  const bool had_focus = state.focus_enabled;
  state.focus_enabled = false;
  state.rebuild_scene = had_focus;
  state.reset_camera = false;
  state.camera_dx = dx;
  state.camera_dy = dy;
  return true;
}

bool isOnlyClose(const io::EmbeddedCommandLine& command, std::ostream& output,
                 std::uint64_t vtk_request_id = 0) {
  if (command.arguments.empty()) return true;
  io::emitEmbeddedError(output, "close 不接受参数", vtk_request_id);
  return false;
}

bool parseNavigationRequest(const io::EmbeddedCommandLine& command, const Vehicle& base_vehicle,
                            const PlannerOptions& base_planner, bool map_inflated,
                            std::uint64_t& id, Vehicle& vehicle, PlannerOptions& planner,
                            std::vector<PathPoint>& waypoints, std::string& error) {
  const auto& args = command.arguments;
  if (args.size() < 9) {
    error = "导航格式应为 check|plan 编号 长 宽 安全余量 转弯半径 hybrid|grid 倒车0|1 平滑0|1 点数 X Y yaw|auto…";
    return false;
  }

  const std::string& id_text = args[0];
  if (id_text.empty() || id_text.find_first_not_of("0123456789") != std::string::npos) {
    error = "导航请求编号必须为正整数";
    return false;
  }
  try {
    id = std::stoull(id_text);
  } catch (const std::exception&) {
    id = 0;
  }
  if (id == 0 || id > 9007199254740991ULL) {
    id = 0;
    error = "导航请求编号超出有效范围";
    return false;
  }

  vehicle = base_vehicle;
  planner = base_planner;
  const auto number = [&](std::size_t index, double minimum, double maximum, double& target) {
    return io::parseEmbeddedNumber(args[index], minimum, maximum, target);
  };
  if (!number(1, 0, 100, vehicle.length) || vehicle.length <= 0 ||
      !number(2, 0, 100, vehicle.width) || vehicle.width <= 0 ||
      !number(3, 0, 10, vehicle.safety_margin) ||
      !number(4, 0, 1000, vehicle.min_turn_radius) || vehicle.min_turn_radius <= 0 ||
      (args[5] != "hybrid" && args[5] != "grid") ||
      (args[6] != "0" && args[6] != "1") ||
      (args[7] != "0" && args[7] != "1")) {
    error = "导航格式应为 check|plan 编号 长 宽 安全余量 转弯半径 hybrid|grid 倒车0|1 平滑0|1 点数 X Y yaw|auto…";
    return false;
  }
  planner.planner = args[5];
  planner.allow_reverse = args[6] == "1";
  planner.smooth = args[7] == "1";
  int count = 0;
  const int minimum_count = command.verb == "check" ? 1 : 2;
  if (!io::parseEmbeddedInteger(args[8], minimum_count, 256, count)) {
    error = "路径点数量或坐标无效；坐标、航向必须为有限数值，未指定航向应填写 auto";
    return false;
  }
  const std::size_t legacy_size = 9 + static_cast<std::size_t>(count) * 3;
  if (args.size() == legacy_size + 2) {
    int max_expansions = 0;
    if (!number(args.size() - 2, 0.1, 120, planner.time_limit_s) ||
        !io::parseEmbeddedInteger(args.back(), 1000, 5000000, max_expansions)) {
      error = "规划预算超出范围；时间上限应为0.1至120秒，Hybrid扩展数应为1000至5000000";
      return false;
    }
    planner.max_expansions = max_expansions;
  } else if (args.size() != legacy_size) {
    error = "路径点数量、坐标或规划预算无效；坐标、航向必须为有限数值";
    return false;
  }

  waypoints.clear();
  waypoints.reserve(static_cast<std::size_t>(count));
  for (int i = 0; i < count; ++i) {
    const std::size_t offset = 9 + static_cast<std::size_t>(i) * 3;
    PathPoint point;
    if (!number(offset, -1000000, 1000000, point.x) ||
        !number(offset + 1, -1000000, 1000000, point.y)) {
      error = "路径点数量或坐标无效；坐标、航向必须为有限数值，未指定航向应填写 auto";
      return false;
    }
    if (args[offset + 2] == "auto") {
      point.yaw = missingHeight;
    } else if (!number(offset + 2, -1000000, 1000000, point.yaw)) {
      error = "路径点数量或坐标无效；坐标、航向必须为有限数值，未指定航向应填写 auto";
      return false;
    }
    waypoints.push_back(point);
  }

  if (map_inflated &&
      (vehicle.length != base_vehicle.length || vehicle.width != base_vehicle.width ||
       vehicle.safety_margin != base_vehicle.safety_margin)) {
    error = "已启用地图膨胀，修改车长、车宽或安全余量后需要重新构建代价地图";
    return false;
  }
  return true;
}

}  // namespace

EmbeddedNavigationSession::EmbeddedNavigationSession(
    const DebugStages& stages, const GroundResult& ground, const Costmap& costmap,
    const std::vector<PathPoint>& initial_path, const PlanResult& initial_plan,
    const PipelineOptions& options, const PlannerOptions& planner, std::string title,
    std::string frame_path, NavigationSceneRenderer render)
    : stages_(stages), ground_(ground), costmap_(costmap), path_(initial_path),
      initial_plan_(initial_plan), options_(options), planner_(planner), title_(std::move(title)),
      frame_path_(std::move(frame_path)), render_(std::move(render)), vehicle_(options.vehicle) {
  if (!render_) throw std::invalid_argument("内嵌VTK会话缺少场景渲染回调");
  view_state_.route_status = routeStatus(initial_plan_);
  view_state_.reset_camera = true;
}

void EmbeddedNavigationSession::run(std::istream& input, std::ostream& output) {
  output << "@@VTK_COMMANDS 1\n" << std::flush;
  if (!renderNavigation(view_state_, stages_, ground_, costmap_, path_, vehicle_, title_, render_,
                        output, true)) {
    return;
  }

  std::string line;
  while (std::getline(input, line)) {
    io::EmbeddedCommandLine command;
    std::string error;
    if (!io::parseEmbeddedCommandLine(line, command, error)) {
      io::emitEmbeddedError(output, error, command.vtk_request_id);
      continue;
    }

    if (command.vtk_request_id != 0 && command.verb != "view" && command.verb != "focus" &&
        command.verb != "drag" && command.verb != "wheel" && command.verb != "reset") {
      io::emitEmbeddedError(output, "带编号VTK命令只支持视图与相机控制", command.vtk_request_id);
      continue;
    }
    if (command.verb == "view") {
      if (parseView(command, view_state_,
                    [](EmbeddedStage, std::string&) { return true; }, output,
                    command.vtk_request_id)) {
        renderNavigation(view_state_, stages_, ground_, costmap_, path_, vehicle_, title_, render_,
                         output, false, "渲染帧失败：", command.vtk_request_id);
      }
      continue;
    }
    if (command.verb == "focus") {
      if (parseFocus(command, view_state_, output, command.vtk_request_id)) {
        renderNavigation(view_state_, stages_, ground_, costmap_, path_, vehicle_, title_, render_,
                         output, false, "渲染帧失败：", command.vtk_request_id);
      }
      continue;
    }
    if (command.verb == "drag" || command.verb == "wheel" || command.verb == "reset") {
      if (parseCameraCommand(command, view_state_, output, command.vtk_request_id)) {
        renderNavigation(view_state_, stages_, ground_, costmap_, path_, vehicle_, title_, render_,
                         output, false, "渲染帧失败：", command.vtk_request_id);
      }
      continue;
    }
    if (command.verb == "close") {
      if (isOnlyClose(command, output, command.vtk_request_id)) break;
      continue;
    }
    if (command.verb != "check" && command.verb != "plan") {
      io::emitEmbeddedError(output,
          "未知命令，仅支持 check、plan、view、focus、drag、wheel、reset、close",
          command.vtk_request_id);
      continue;
    }

    std::uint64_t id = 0;
    Vehicle requested_vehicle;
    PlannerOptions planner;
    std::vector<PathPoint> waypoints;
    error.clear();
    if (!parseNavigationRequest(command, options_.vehicle, planner_, options_.enable_inflation,
                                id, requested_vehicle, planner, waypoints, error)) {
      emitNavigationFailure(output, id, error);
      continue;
    }
    try {
      const auto started = std::chrono::steady_clock::now();
      if (command.verb == "check") {
        const auto checks = checkWaypoints(costmap_, requested_vehicle, waypoints, planner);
        output << "@@NAV_RESULT " << id << " {\"ok\":true,\"checks\":"
               << waypointChecksJson(checks) << "}\n" << std::flush;
        continue;
      }

      const auto result = planWaypoints(costmap_, requested_vehicle, waypoints, planner);
      const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
          std::chrono::steady_clock::now() - started).count();
      std::string export_error;
      const auto export_dir = std::filesystem::u8path(frame_path_).parent_path().u8string();
      if (!exportPlanForUi(result, export_dir, export_error)) {
        emitNavigationFailure(output, id, export_error);
        continue;
      }
      path_ = result.path;
      vehicle_ = requested_vehicle;
      view_state_.route_status = routeStatus(result);
      view_state_.rebuild_scene = true;
      view_state_.reset_camera = false;
      view_state_.camera_action = EmbeddedCameraAction::None;
      renderNavigation(view_state_, stages_, ground_, costmap_, path_, vehicle_, title_, render_,
                       output, false, "规划结果已返回，但刷新内嵌视图失败：");
      output << "@@NAV_RESULT " << id << " {\"ok\":true,\"elapsed_ms\":" << elapsed << ','
             << planResultJson(result).substr(1) << '\n' << std::flush;
    } catch (const std::exception& exception) {
      emitNavigationFailure(output, id, std::string("导航请求失败：") + exception.what());
    }
  }
}

EmbeddedNativeSession::EmbeddedNativeSession(const NativeOutput& native_output,
                                             std::string title,
                                             NativeSceneRenderer render)
    : native_output_(native_output), title_(std::move(title)), render_(std::move(render)) {
  if (!render_) throw std::invalid_argument("原生内嵌VTK会话缺少场景渲染回调");
  view_state_.stage = EmbeddedStage::Terrain;
  view_state_.reset_camera = true;
}

void EmbeddedNativeSession::run(std::istream& input, std::ostream& output) {
  output << "@@VTK_COMMANDS 1\n" << std::flush;
  if (!renderNative(view_state_, native_output_, title_, render_, output, true)) return;
  std::string line;
  while (std::getline(input, line)) {
    io::EmbeddedCommandLine command;
    std::string error;
    if (!io::parseEmbeddedCommandLine(line, command, error)) {
      io::emitEmbeddedError(output, error, command.vtk_request_id);
      continue;
    }
    if (command.vtk_request_id != 0 && command.verb != "view" && command.verb != "focus" &&
        command.verb != "drag" && command.verb != "wheel" && command.verb != "reset") {
      io::emitEmbeddedError(output, "带编号VTK命令只支持视图与相机控制", command.vtk_request_id);
      continue;
    }
    if (command.verb == "view") {
      const bool valid = parseView(command, view_state_,
          [&](EmbeddedStage stage, std::string& message) {
            return nativeStageSupported(native_output_, stage, message);
          }, output, command.vtk_request_id);
      if (valid) renderNative(view_state_, native_output_, title_, render_, output,
                              false, command.vtk_request_id);
      continue;
    }
    if (command.verb == "focus") {
      if (parseFocus(command, view_state_, output, command.vtk_request_id)) {
        renderNative(view_state_, native_output_, title_, render_, output,
                     false, command.vtk_request_id);
      }
      continue;
    }
    if (command.verb == "drag" || command.verb == "wheel" || command.verb == "reset") {
      if (parseCameraCommand(command, view_state_, output, command.vtk_request_id)) {
        renderNative(view_state_, native_output_, title_, render_, output,
                     false, command.vtk_request_id);
      }
      continue;
    }
    if (command.verb == "close") {
      if (isOnlyClose(command, output, command.vtk_request_id)) break;
      continue;
    }
    io::emitEmbeddedError(output,
        "原生输出仅支持 view、focus、drag、wheel、reset、close；不支持代价地图、车辆检查或路径规划",
        command.vtk_request_id);
  }
}

void showEmbeddedVtk(const DebugStages& stages, const GroundResult& ground,
                     const Costmap& costmap, const std::vector<PathPoint>& initial_path,
                     const PlanResult& initial_plan, const PipelineOptions& options,
                     const PlannerOptions& planner, const std::string& title,
                     const std::string& frame_path, const NavigationSceneRenderer& render,
                     std::istream& input, std::ostream& output) {
  if (frame_path.empty()) throw std::invalid_argument("内嵌VTK缺少帧图像路径");
  EmbeddedNavigationSession session(stages, ground, costmap, initial_path, initial_plan,
                                    options, planner, title, frame_path, render);
  session.run(input, output);
}

void showEmbeddedNativeVtk(const NativeOutput& native_output, const std::string& title,
                           const std::string& frame_path, const NativeSceneRenderer& render,
                           std::istream& input, std::ostream& output) {
  if (frame_path.empty()) throw std::invalid_argument("原生内嵌VTK缺少帧图像路径");
  EmbeddedNativeSession session(native_output, title, render);
  session.run(input, output);
}

}  // namespace pcdnav::controllers
