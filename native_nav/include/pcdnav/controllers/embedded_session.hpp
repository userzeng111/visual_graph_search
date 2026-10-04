#pragma once

#include "pcdnav/model/embedded_view.hpp"

#include <functional>
#include <cstdint>
#include <iosfwd>
#include <string>
#include <vector>

namespace pcdnav::controllers {

using NavigationSceneRenderer = std::function<std::uint64_t(const EmbeddedNavigationScene&)>;
using NativeSceneRenderer = std::function<std::uint64_t(const EmbeddedNativeScene&)>;

class EmbeddedNavigationSession {
 public:
  EmbeddedNavigationSession(const DebugStages& stages, const GroundResult& ground,
                            const Costmap& costmap, const std::vector<PathPoint>& initial_path,
                            const PlanResult& initial_plan, const PipelineOptions& options,
                            const PlannerOptions& planner, std::string title,
                            std::string frame_path, NavigationSceneRenderer render);

  // stages、ground、costmap及render捕获的对象需活到run返回；options按值保存，绘制同步消费借用数据。
  void run(std::istream& input, std::ostream& output);

 private:
  const DebugStages& stages_;
  const GroundResult& ground_;
  const Costmap& costmap_;
  std::vector<PathPoint> path_;
  PlanResult initial_plan_;
  PipelineOptions options_;
  PlannerOptions planner_;
  std::string title_;
  std::string frame_path_;
  NavigationSceneRenderer render_;
  EmbeddedViewState view_state_;
  Vehicle vehicle_;
};

class EmbeddedNativeSession {
 public:
  EmbeddedNativeSession(const NativeOutput& native_output, std::string title,
                        NativeSceneRenderer render);

  // native_output及render捕获的对象需活到run返回；绘制回调同步消费借用数据。
  void run(std::istream& input, std::ostream& output);

 private:
  const NativeOutput& native_output_;
  std::string title_;
  NativeSceneRenderer render_;
  EmbeddedViewState view_state_;
};

// 与旧showEmbedded*调用点同名的注入式入口。绘制端、输入流和输出流均由调用方提供。
void showEmbeddedVtk(const DebugStages& stages, const GroundResult& ground,
                     const Costmap& costmap, const std::vector<PathPoint>& initial_path,
                     const PlanResult& initial_plan, const PipelineOptions& options,
                     const PlannerOptions& planner, const std::string& title,
                     const std::string& frame_path, const NavigationSceneRenderer& render,
                     std::istream& input, std::ostream& output);

void showEmbeddedNativeVtk(const NativeOutput& native_output, const std::string& title,
                           const std::string& frame_path, const NativeSceneRenderer& render,
                           std::istream& input, std::ostream& output);

}  // namespace pcdnav::controllers
