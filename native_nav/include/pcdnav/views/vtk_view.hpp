#pragma once

#include "pcdnav/model/embedded_view.hpp"
#include "pcdnav/model/scene.hpp"

#include <functional>
#include <memory>
#include <string>

namespace pcdnav::views {

using ViewLogCallback = std::function<void(const std::string&)>;

void showVtk(const VtkScene& scene, const std::string& title,
             const std::string& screenshot = "", bool interactive = true,
             const ViewLogCallback& on_log = {});

class EmbeddedVtkView {
 public:
  explicit EmbeddedVtkView(std::string frame_path, ViewLogCallback on_log = {});
  ~EmbeddedVtkView();
  EmbeddedVtkView(EmbeddedVtkView&&) noexcept;
  EmbeddedVtkView& operator=(EmbeddedVtkView&&) noexcept;
  EmbeddedVtkView(const EmbeddedVtkView&) = delete;
  EmbeddedVtkView& operator=(const EmbeddedVtkView&) = delete;

  std::uint64_t renderNavigation(const EmbeddedNavigationScene& scene);
  std::uint64_t renderNative(const EmbeddedNativeScene& scene);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace pcdnav::views
