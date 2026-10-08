#include "pcdnav/io/embedded_protocol.hpp"

#include <cmath>
#include <ostream>
#include <sstream>
#include <utility>

namespace pcdnav::io {

bool parseEmbeddedCommandLine(const std::string& line, EmbeddedCommandLine& command,
                              std::string& error) {
  command = {};
  std::istringstream input(line);
  if (!(input >> command.verb)) {
    error = "命令为空";
    return false;
  }
  if (command.verb == "vtk") {
    std::string request_id;
    if (!(input >> request_id) || request_id.empty() ||
        request_id.find_first_not_of("0123456789") != std::string::npos) {
      error = "VTK命令编号无效";
      return false;
    }
    try {
      std::size_t consumed = 0;
      const auto parsed = std::stoull(request_id, &consumed, 10);
      if (consumed != request_id.size() || parsed == 0 || parsed > 9007199254740991ULL) {
        error = "VTK命令编号超出有效范围";
        return false;
      }
      command.vtk_request_id = parsed;
    } catch (const std::exception&) {
      error = "VTK命令编号超出有效范围";
      return false;
    }
    if (!(input >> command.verb)) {
      error = "VTK命令缺少视图指令";
      return false;
    }
  }
  std::string argument;
  while (input >> argument) command.arguments.push_back(std::move(argument));
  error.clear();
  return true;
}

bool parseEmbeddedInteger(const std::string& text, int minimum, int maximum, int& value) {
  try {
    std::size_t consumed = 0;
    const long long parsed = std::stoll(text, &consumed, 10);
    if (consumed != text.size() || parsed < minimum || parsed > maximum) return false;
    value = static_cast<int>(parsed);
    return true;
  } catch (const std::exception&) {
    return false;
  }
}

bool parseEmbeddedNumber(const std::string& text, double minimum, double maximum, double& value) {
  try {
    std::size_t consumed = 0;
    const double parsed = std::stod(text, &consumed);
    if (consumed != text.size() || !std::isfinite(parsed) || parsed < minimum || parsed > maximum) {
      return false;
    }
    value = parsed;
    return true;
  } catch (const std::exception&) {
    return false;
  }
}

bool parseEmbeddedStage(const std::string& text, EmbeddedStage& stage) {
  static constexpr std::pair<const char*, EmbeddedStage> stages[] = {
      {"raw", EmbeddedStage::Raw},
      {"filtered", EmbeddedStage::Filtered},
      {"rejected", EmbeddedStage::Rejected},
      {"voxel", EmbeddedStage::Voxel},
      {"patches", EmbeddedStage::Patches},
      {"terrain", EmbeddedStage::Terrain},
      {"segmentation", EmbeddedStage::Segmentation},
      {"relative", EmbeddedStage::Relative},
      {"post_noise", EmbeddedStage::PostNoise},
      {"post_noise_rejected", EmbeddedStage::PostNoiseRejected},
      {"normalized_ground", EmbeddedStage::NormalizedGround},
      {"removed_ghost", EmbeddedStage::RemovedGhost},
      {"ground", EmbeddedStage::Ground},
      {"obstacles", EmbeddedStage::Obstacles},
      {"costmap", EmbeddedStage::Costmap},
      {"top", EmbeddedStage::Top},
      {"ground_completion", EmbeddedStage::GroundCompletion},
  };
  for (const auto& [name, candidate] : stages) {
    if (text == name) {
      stage = candidate;
      return true;
    }
  }
  return false;
}

void emitPipelineStage(std::ostream& output, const PipelineStageRecord& record) {
  output << "@@PIPELINE_STAGE {\"stage\":\"" << record.stage
         << "\",\"elapsed_ms\":" << record.elapsed_ms
         << ",\"skipped\":" << (record.skipped ? "true" : "false")
         << ",\"input_count\":" << record.input_count
         << ",\"input_kind\":\"" << record.input_kind
         << "\",\"output_count\":" << record.output_count
         << ",\"output_kind\":\"" << record.output_kind << "\"";
  for (const auto& metric : record.metrics) {
    output << ",\"" << metric.first << "\":" << metric.second;
  }
  output << "}\n" << std::flush;
}

void emitEmbeddedError(std::ostream& output, const std::string& message,
                       std::uint64_t vtk_request_id) {
  output << "@@VTK_ERROR ";
  if (vtk_request_id != 0) output << vtk_request_id << ' ';
  output << message << '\n' << std::flush;
}

void emitVtkFrame(std::ostream& output, std::uint64_t frame_number,
                  std::uint64_t vtk_request_id) {
  output << "@@VTK_FRAME " << frame_number;
  if (vtk_request_id != 0) output << ' ' << vtk_request_id;
  output << '\n' << std::flush;
}

}  // namespace pcdnav::io
