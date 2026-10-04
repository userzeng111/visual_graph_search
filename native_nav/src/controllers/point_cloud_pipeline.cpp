#include "pcdnav/controllers/point_cloud_pipeline.hpp"
#include "pcdnav/algorithms/point_cloud.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>
namespace pcdnav {
DebugStages preparePointCloud(const CloudPtr& input, const PipelineOptions& options,
                              const std::vector<double>& roi,
                              const PipelineStageCallback& on_stage) {
  using Clock = std::chrono::steady_clock;
  if (!std::isfinite(options.voxel_size) || options.voxel_size < 0.0) {
    throw std::invalid_argument("体素降采样尺寸必须是非负有限数值");
  }
  const auto report = [&](const std::string& stage, Clock::time_point started,
                          bool skipped, std::size_t input_count,
                          std::size_t output_count) {
    if (!on_stage) return;
    PipelineStageRecord record;
    record.stage = stage;
    record.elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        Clock::now() - started).count();
    record.skipped = skipped;
    record.input_count = input_count;
    record.output_count = output_count;
    on_stage(record);
  };

  DebugStages stages;
  stages.raw = input ? input : CloudPtr(new CloudT());
  if (!roi.empty()) {
    if (roi.size() != 4 || !std::all_of(roi.begin(), roi.end(),
                                        [](double value) { return std::isfinite(value); }) ||
        roi[0] >= roi[2] || roi[1] >= roi[3]) {
      throw std::invalid_argument("局部范围应为有限的 xmin,ymin,xmax,ymax");
    }
    const auto started = Clock::now();
    const std::size_t input_count = stages.raw->size();
    CloudPtr cropped = CloudPtr(new CloudT());
    cropped->reserve(input_count);
    for (const auto& point : stages.raw->points) {
      if (point.x >= roi[0] && point.y >= roi[1] &&
          point.x <= roi[2] && point.y <= roi[3]) {
        cropped->push_back(point);
      }
    }
    if (cropped->empty()) throw std::runtime_error("选定的离线区域内没有点云");
    stages.raw = std::move(cropped);
    report("roi", started, false, input_count, stages.raw->size());
  } else {
    report("roi", Clock::now(), true, stages.raw->size(), stages.raw->size());
  }

  const auto voxel_started = Clock::now();
  const std::size_t voxel_input = stages.raw->size();
  stages.voxel = voxelDownsample(stages.raw, options.voxel_size);
  report("voxel", voxel_started, options.voxel_size == 0.0,
         voxel_input, stages.voxel->size());

  const auto noise_started = Clock::now();
  const std::size_t noise_input = stages.voxel->size();
  if (options.enable_noise_filter) {
    stages.filtered = removeIsolatedPoints(stages.voxel, options.noise_radius,
                                            options.noise_min_neighbors, stages.rejected,
                                            options.processing_threads);
  } else {
    stages.filtered = stages.voxel;
    stages.rejected = CloudPtr(new CloudT());
  }
  report("noise", noise_started, !options.enable_noise_filter,
         noise_input, stages.filtered->size());
  return stages;
}
}
