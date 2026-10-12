// candump.h - read and write CAN logs in the Linux candump -l text format:
//   (0012.340000) can0 100#0A000A0001000F7C
// The same format real bus analyzers and SocketCAN tools produce, so a log
// captured on a real vehicle can be replayed through the same decoder.
#pragma once

#include <optional>
#include <string>

#include "tugline/can.h"

namespace tug {

struct LoggedFrame {
  double time = 0.0;
  std::string channel = "can0";
  CanFrame frame;
};

std::string formatCandump(double time, const CanFrame& frame, const std::string& channel = "can0");
std::optional<LoggedFrame> parseCandump(const std::string& line);

// Human-readable decode of a frame, used by the tugdump tool.
std::string describeFrame(const CanFrame& frame);

}  // namespace tug
