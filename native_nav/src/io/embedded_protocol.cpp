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

void emitEmbeddedError(std::ostream& output, const std::string& message) {
  output << "@@VTK_ERROR " << message << '\n' << std::flush;
}

void emitVtkFrame(std::ostream& output, std::uint64_t frame_number) {
  output << "@@VTK_FRAME " << frame_number << '\n' << std::flush;
}

}  // namespace pcdnav::io
