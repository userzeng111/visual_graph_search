#pragma once

#include "pcdnav/model/costmap.hpp"
#include "pcdnav/model/ground.hpp"
#include "pcdnav/model/native_output.hpp"
#include "pcdnav/model/options.hpp"
#include "pcdnav/model/pipeline.hpp"
#include "pcdnav/model/planning.hpp"

#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace pcdnav {

enum class EmbeddedStage {
  Raw, Filtered, Rejected, Voxel, Patches, Terrain, Segmentation, Relative,
  Ground, Obstacles, Costmap, Top, GroundCompletion, PostNoise,
  PostNoiseRejected, NormalizedGround, RemovedGhost
};

enum class EmbeddedCameraAction { None, Rotate, Pan, Zoom, Wheel, Reset };

// 阶段说明、帧渲染或截图写入失败；旧协议将其作为可恢复的 VTK 错误处理。
class EmbeddedViewFrameWriteError final : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

// 一次同步绘制请求。所有引用只在render回调期间有效，视图不得存储这些引用。
struct EmbeddedViewState {
  EmbeddedStage stage = EmbeddedStage::Costmap;
  std::uint8_t region_mask = 0xff;
  std::uint8_t overlay_mask = 27;
  int width = 1280;
  int height = 820;
  int point_size = 1;
  std::string route_status = "路径状态：尚未规划";
  bool focus_enabled = false;
  double focus_x = 0.0;
  double focus_y = 0.0;
  double focus_height = 0.0;
  bool reset_camera = false;
  bool rebuild_scene = true;
  EmbeddedCameraAction camera_action = EmbeddedCameraAction::None;
  double camera_dx = 0.0;
  double camera_dy = 0.0;
};

struct EmbeddedNavigationScene {
  const DebugStages& stages;
  const GroundResult& ground;
  const Costmap& costmap;
  const std::vector<PathPoint>& path;
  const Vehicle& vehicle;
  EmbeddedViewState state;
  std::string title;
};

struct EmbeddedNativeScene {
  const NativeOutput& output;
  EmbeddedViewState state;
  std::string title;
};

}  // namespace pcdnav
