#include "pcdnav/io/cli.hpp"
#include "pcdnav/controllers/pipeline_controller.hpp"
#ifdef PCDNAV_HAS_VTK
#include "pcdnav/controllers/embedded_session.hpp"
#include "pcdnav/views/vtk_view.hpp"
#endif

#include <exception>
#include <iostream>

int main(int argc, char** argv) {
  std::cout << std::unitbuf;
  try {
    const auto request = pcdnav::parseCommandLine(argc, argv);
    if (request.help) { pcdnav::printUsage(std::cout); return 0; }
    pcdnav::PipelineViews presentation;
#ifdef PCDNAV_HAS_VTK
    const auto log = [](const std::string& message) { std::cout << message; };
    presentation.show = [&](const auto& scene, const auto& title, const auto& screenshot, bool interactive) {
      pcdnav::views::showVtk(scene, title, screenshot, interactive, log);
    };
    presentation.navigation = [&](const auto& stages, const auto& ground, const auto& costmap,
        const auto& path, const auto& plan, const auto& options, const auto& planner,
        const auto& title, const auto& frame_path) {
      pcdnav::views::EmbeddedVtkView view(frame_path, log);
      pcdnav::controllers::showEmbeddedVtk(stages, ground, costmap, path, plan, options,
          planner, title, frame_path,
          [&](const auto& snapshot) { return view.renderNavigation(snapshot); },
          std::cin, std::cout);
    };
    presentation.native = [&](const auto& result, const auto& title, const auto& frame_path) {
      pcdnav::views::EmbeddedVtkView view(frame_path, log);
      pcdnav::controllers::showEmbeddedNativeVtk(result, title, frame_path,
          [&](const auto& snapshot) { return view.renderNative(snapshot); },
          std::cin, std::cout);
    };
#endif
    return pcdnav::runPipeline(request, presentation, std::cout);
  } catch (const std::exception& error) {
    std::cerr << "[错误] " << error.what() << "\n";
    return 2;
  }
}
