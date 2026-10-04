#pragma once

// 旧C++入口的兼容装配层。新代码向控制器注入流/渲染回调，不使用此聚合入口。
#include "pcdnav/algorithms/point_cloud.hpp"
#include "pcdnav/algorithms/ground.hpp"
#include "pcdnav/algorithms/costmap.hpp"
#include "pcdnav/algorithms/planning.hpp"
#include "pcdnav/backends/ground.hpp"
#include "pcdnav/controllers/point_cloud_pipeline.hpp"
#include "pcdnav/io/pcd_io.hpp"
#include "pcdnav/io/ui_export.hpp"
#include "pcdnav/views/vtk_view.hpp"
#include "pcdnav/controllers/embedded_session.hpp"
#include <iostream>

namespace pcdnav {

inline void showVtk(const VtkScene& scene, const std::string& title,
                    const std::string& screenshot = "", bool interactive = true) {
  views::showVtk(scene, title, screenshot, interactive,
      [](const std::string& message) { std::cout << message; });
}

inline void showEmbeddedVtk(const DebugStages& stages, const GroundResult& ground,
    const Costmap& costmap, const std::vector<PathPoint>& path, const PlanResult& plan,
    const PipelineOptions& options, const PlannerOptions& planner,
    const std::string& title, const std::string& frame_path) {
  views::EmbeddedVtkView view(frame_path,
      [](const std::string& message) { std::cout << message; });
  controllers::showEmbeddedVtk(stages, ground, costmap, path, plan, options, planner,
      title, frame_path, [&](const auto& scene) { return view.renderNavigation(scene); },
      std::cin, std::cout);
}

inline void showEmbeddedNativeVtk(const NativeOutput& result, const std::string& title,
                                  const std::string& frame_path) {
  views::EmbeddedVtkView view(frame_path,
      [](const std::string& message) { std::cout << message; });
  controllers::showEmbeddedNativeVtk(result, title, frame_path,
      [&](const auto& scene) { return view.renderNative(scene); }, std::cin, std::cout);
}

} // namespace pcdnav
