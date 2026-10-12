#include "tugline/diagnostics.h"

#include <cstdio>

namespace tug {

const std::vector<FaultInfo>& faultTable() {
  static const std::vector<FaultInfo> table = {
      {fault::kEStopDiscrepancy, "ESTOP_DISCREPANCY", Severity::Critical},
      {fault::kEStopSignalLost, "ESTOP_SIGNAL_LOST", Severity::Critical},
      {fault::kScanStale, "SCAN_STALE", Severity::Protective},
      {fault::kScanCrcError, "SCAN_CRC_ERROR", Severity::Warning},
      {fault::kFleetCommsLost, "FLEET_COMMS_LOST", Severity::Protective},
      {fault::kOverspeed, "OVERSPEED", Severity::Critical},
      {fault::kDriveTracking, "DRIVE_TRACKING", Severity::Critical},
      {fault::kDriveFeedbackLost, "DRIVE_FEEDBACK_LOST", Severity::Critical},
      {fault::kImuLost, "IMU_LOST", Severity::Warning},
      {fault::kHandshakeTimeout, "HANDSHAKE_TIMEOUT", Severity::Warning},
      {fault::kHandshakeRefused, "HANDSHAKE_REFUSED", Severity::Warning},
      {fault::kDockTolerance, "DOCK_OUT_OF_TOLERANCE", Severity::Warning},
      {fault::kSelfTestFailed, "SELF_TEST_FAILED", Severity::Critical},
      {fault::kRouteNotFound, "ROUTE_NOT_FOUND", Severity::Warning},
  };
  return table;
}

const FaultInfo* faultInfo(uint16_t code) {
  for (const FaultInfo& f : faultTable())
    if (f.code == code) return &f;
  return nullptr;
}

std::string faultName(uint16_t code) {
  if (const FaultInfo* f = faultInfo(code)) return f->name;
  char buf[16];
  std::snprintf(buf, sizeof buf, "0x%04X", code);
  return buf;
}

std::optional<uint16_t> faultCodeByName(const std::string& name) {
  for (const FaultInfo& f : faultTable())
    if (name == f.name) return f.code;
  return std::nullopt;
}

namespace {
uint8_t severityOf(uint16_t code) {
  const FaultInfo* f = faultInfo(code);
  return static_cast<uint8_t>(f ? f->severity : Severity::Warning);
}
}  // namespace

bool Diagnostics::raise(uint16_t code, double t) {
  FaultRecord& r = records_[code];
  r.code = code;
  if (r.active) return false;
  if (r.count == 0) r.first_seen = t;
  r.active = true;
  if (r.count < 0xFFFF) ++r.count;
  r.last_change = t;
  changes_.push_back(DiagFrame{code, severityOf(code), true, r.count});
  return true;
}

bool Diagnostics::clear(uint16_t code, double t) {
  auto it = records_.find(code);
  if (it == records_.end() || !it->second.active) return false;
  it->second.active = false;
  it->second.last_change = t;
  changes_.push_back(DiagFrame{code, severityOf(code), false, it->second.count});
  return true;
}

bool Diagnostics::active(uint16_t code) const {
  auto it = records_.find(code);
  return it != records_.end() && it->second.active;
}

bool Diagnostics::anyActive(Severity severity) const {
  for (const auto& [code, r] : records_)
    if (r.active && severityOf(code) == static_cast<uint8_t>(severity)) return true;
  return false;
}

std::vector<uint16_t> Diagnostics::activeCodes() const {
  std::vector<uint16_t> out;
  for (const auto& [code, r] : records_)
    if (r.active) out.push_back(code);
  return out;
}

std::vector<DiagFrame> Diagnostics::takeChanges() {
  std::vector<DiagFrame> out;
  out.swap(changes_);
  return out;
}

}  // namespace tug
