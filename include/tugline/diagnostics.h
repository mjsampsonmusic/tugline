// diagnostics.h - fault codes, severities, and the active/history fault table.
// Each change is broadcast once as a DIAG frame so service tools and the fleet
// manager see faults as they happen, and the count survives after they clear.
#pragma once

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "tugline/can.h"

namespace tug {

enum class Severity : uint8_t { Info = 0, Warning = 1, Protective = 2, Critical = 3 };

namespace fault {
constexpr uint16_t kEStopDiscrepancy = 0x0101;
constexpr uint16_t kEStopSignalLost = 0x0102;
constexpr uint16_t kScanStale = 0x0201;
constexpr uint16_t kScanCrcError = 0x0202;
constexpr uint16_t kFleetCommsLost = 0x0301;
constexpr uint16_t kOverspeed = 0x0401;
constexpr uint16_t kDriveTracking = 0x0402;
constexpr uint16_t kDriveFeedbackLost = 0x0403;
constexpr uint16_t kImuLost = 0x0404;
constexpr uint16_t kHandshakeTimeout = 0x0601;
constexpr uint16_t kHandshakeRefused = 0x0602;
constexpr uint16_t kDockTolerance = 0x0603;
constexpr uint16_t kSelfTestFailed = 0x0701;
constexpr uint16_t kRouteNotFound = 0x0801;
}  // namespace fault

struct FaultInfo {
  uint16_t code;
  const char* name;
  Severity severity;
};

const std::vector<FaultInfo>& faultTable();
const FaultInfo* faultInfo(uint16_t code);
std::string faultName(uint16_t code);
std::optional<uint16_t> faultCodeByName(const std::string& name);

struct FaultRecord {
  uint16_t code = 0;
  bool active = false;
  uint16_t count = 0;
  double first_seen = 0.0;
  double last_change = 0.0;
};

class Diagnostics {
 public:
  // Returns true when the fault was not already active.
  bool raise(uint16_t code, double t);
  bool clear(uint16_t code, double t);
  void set(uint16_t code, bool on, double t) { on ? (void)raise(code, t) : (void)clear(code, t); }

  bool active(uint16_t code) const;
  bool anyActive(Severity severity) const;
  std::vector<uint16_t> activeCodes() const;
  const std::map<uint16_t, FaultRecord>& records() const { return records_; }

  // DIAG frames for every change since the last call.
  std::vector<DiagFrame> takeChanges();

 private:
  std::map<uint16_t, FaultRecord> records_;
  std::vector<DiagFrame> changes_;
};

}  // namespace tug
