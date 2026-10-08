#pragma once

#include "pcdnav/model/embedded_view.hpp"
#include "pcdnav/model/pipeline.hpp"

#include <cstdint>
#include <iosfwd>
#include <string>
#include <vector>

namespace pcdnav::io {

struct EmbeddedCommandLine {
  std::string verb;
  std::vector<std::string> arguments;
  std::uint64_t vtk_request_id = 0;
};

bool parseEmbeddedCommandLine(const std::string& line, EmbeddedCommandLine& command,
                              std::string& error);
bool parseEmbeddedInteger(const std::string& text, int minimum, int maximum, int& value);
bool parseEmbeddedNumber(const std::string& text, double minimum, double maximum, double& value);
bool parseEmbeddedStage(const std::string& text, EmbeddedStage& stage);

void emitPipelineStage(std::ostream& output, const PipelineStageRecord& record);
void emitEmbeddedError(std::ostream& output, const std::string& message,
                       std::uint64_t vtk_request_id = 0);
void emitVtkFrame(std::ostream& output, std::uint64_t frame_number,
                  std::uint64_t vtk_request_id = 0);

}  // namespace pcdnav::io
