#include "pcdnav/controllers/pipeline_controller.hpp"

#include <chrono>
#include <filesystem>
#include <fstream>
#include <future>
#include <iostream>
#include <iterator>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>

namespace {

void require(bool condition, const std::string& message) {
  if (!condition) throw std::runtime_error(message);
}

struct CurrentDirectoryGuard {
  explicit CurrentDirectoryGuard(const std::filesystem::path& path)
      : original(std::filesystem::current_path()) {
    std::filesystem::create_directories(path);
    std::filesystem::current_path(path);
  }
  ~CurrentDirectoryGuard() {
    std::error_code error;
    std::filesystem::current_path(original, error);
  }
  std::filesystem::path original;
};

std::filesystem::path temporaryRoot() {
  const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
  auto path = std::filesystem::temp_directory_path() /
      ("pcdnav_pipeline_session_" + std::to_string(stamp));
  std::filesystem::create_directories(path);
  return path;
}

void writeFlatPcd(const std::filesystem::path& file) {
  std::ofstream output(file, std::ios::binary | std::ios::trunc);
  require(static_cast<bool>(output), "无法创建会话隔离用PCD");
  output << "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
            "WIDTH 861\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS 861\nDATA ascii\n";
  for (int x = 0; x <= 40; ++x) {
    for (int y = 0; y <= 20; ++y) {
      output << (x / 2) << '.' << ((x % 2) * 5) << ' '
             << (y / 2) << '.' << ((y % 2) * 5) << " 0\n";
    }
  }
  require(static_cast<bool>(output), "会话隔离用PCD写入失败");
}

pcdnav::PipelineRequest requestFor(const std::filesystem::path& pcd,
                                   const std::filesystem::path& output,
                                   double resolution, double inlier, double classify,
                                   int threads) {
  pcdnav::PipelineRequest request;
  request.pcd = pcd.u8string();
  request.out = output.u8string();
  request.roi = {0.0, 0.0, 20.0, 10.0};
  request.cost_only = true;
  request.opt.resolution = resolution;
  request.opt.noise_radius = 0.8;
  request.opt.processing_threads = threads;
  request.opt.ground.voxel_xy = 6.0;
  request.opt.ground.inlier_threshold = inlier;
  request.opt.ground.classification_threshold = classify;
  request.opt.ground.support_radius = 0.8;
  request.opt.ground.min_inliers = 6;
  request.opt.ground.max_rms = 0.08;
  request.opt.ground.cluster_tolerance = 0.8;
  return request;
}

std::string run(pcdnav::PipelineRequest request) {
  std::ostringstream output;
  const int result = pcdnav::runPipeline(std::move(request), {}, output);
  require(result == 0, "独立建图会话返回 " + std::to_string(result) + "：\n" + output.str());
  return output.str();
}

std::string readText(const std::filesystem::path& file) {
  std::ifstream input(file, std::ios::binary);
  require(static_cast<bool>(input), "缺少会话导出文件：" + file.u8string());
  return std::string(std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>());
}

std::string withoutElapsedTimes(std::string text) {
  static const std::regex elapsed(R"REGEX("(?:elapsed_ms|ground_separation_ms|post_noise_ms)"\s*:\s*\d+)REGEX");
  return std::regex_replace(text, elapsed, "\"elapsed_ms\":0");
}

void compareStableExports(const std::filesystem::path& first,
                          const std::filesystem::path& second) {
  for (const char* name : {"region.raw", "layer_mask.raw", "lethal.raw", "inflated.raw",
                           "ground_completion.json", "path.json", "stage_raw.xyz", "stage_ground.xyz",
                           "stage_obstacles.xyz", "stage_rejected.xyz"}) {
    require(readText(first / name) == readText(second / name),
            std::string("请求交替后输出被另一会话污染：") + name);
  }
  for (const char* name : {"meta.json", "refinement_stages.json"}) {
    require(withoutElapsedTimes(readText(first / name)) ==
            withoutElapsedTimes(readText(second / name)),
            std::string("请求交替后稳定元数据被另一会话污染：") + name);
  }
}

void testPipelineRequestsDoNotLeakAcrossConcurrentOrSequentialRuns() {
  const auto root = temporaryRoot();
  struct RemoveDirectory {
    std::filesystem::path path;
    ~RemoveDirectory() { std::error_code error; std::filesystem::remove_all(path, error); }
  } cleanup{root};
  const auto pcd_a = root / "flat_a.pcd";
  writeFlatPcd(pcd_a);

  const auto out_a = root / "a_first";
  const auto out_b = root / "b";
  const auto out_a_again = root / "a_again";
  auto request_a = requestFor(pcd_a, out_a, 0.5, 0.12, 0.06, 1);
  auto request_b = requestFor(pcd_a, out_b, 0.25, 0.2, 0.1, 2);
  auto first = std::async(std::launch::async, [request = request_a]() mutable {
    return run(std::move(request));
  });
  auto second = std::async(std::launch::async, [request = request_b]() mutable {
    return run(std::move(request));
  });
  const std::string log_a = first.get();
  const std::string log_b = second.get();

  require(log_a.find(out_a.u8string()) != std::string::npos &&
          log_a.find(out_b.u8string()) == std::string::npos,
          "并发会话A的日志混入会话B输出目录");
  require(log_b.find(out_b.u8string()) != std::string::npos &&
          log_b.find(out_a.u8string()) == std::string::npos,
          "并发会话B的日志混入会话A输出目录");

  const std::string meta_a = readText(out_a / "meta.json");
  const std::string meta_b = readText(out_b / "meta.json");
  require(meta_a.find("\"resolution\":0.5") != std::string::npos &&
          meta_a.find("\"ground_inlier_threshold\":0.12") != std::string::npos &&
          meta_a.find("\"ground_classification_threshold\":0.06") != std::string::npos,
          "会话A导出的参数被其他请求覆盖");
  require(meta_b.find("\"resolution\":0.25") != std::string::npos &&
          meta_b.find("\"ground_inlier_threshold\":0.2") != std::string::npos &&
          meta_b.find("\"ground_classification_threshold\":0.1") != std::string::npos,
          "会话B导出的参数被其他请求覆盖");

  auto repeated = requestFor(pcd_a, out_a_again, 0.5, 0.12, 0.06, 1);
  (void)run(std::move(repeated));
  compareStableExports(out_a, out_a_again);
}

}  // namespace

int main() {
  try {
    const auto root = temporaryRoot();
    struct RemoveDirectory {
      std::filesystem::path path;
      ~RemoveDirectory() { std::error_code error; std::filesystem::remove_all(path, error); }
    } cleanup{root};
    CurrentDirectoryGuard current(root / "working_directory");
    testPipelineRequestsDoNotLeakAcrossConcurrentOrSequentialRuns();
    std::cout << "建图请求并发/交替状态隔离通过\n";
  } catch (const std::exception& error) {
    std::cerr << "建图请求隔离失败：" << error.what() << '\n';
    return 1;
  }
  return 0;
}
