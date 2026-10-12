#include "tugline/candump.h"

#include <cctype>
#include <cstdio>
#include <sstream>

namespace tug {

std::string formatCandump(double time, const CanFrame& frame, const std::string& channel) {
  char head[64];
  std::snprintf(head, sizeof(head), "(%011.6f) %s %03X#", time, channel.c_str(), frame.id);
  std::string out = head;
  for (int i = 0; i < frame.dlc; ++i) {
    char b[3];
    std::snprintf(b, sizeof(b), "%02X", frame.data[static_cast<std::size_t>(i)]);
    out += b;
  }
  return out;
}

namespace {
int hexValue(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}
}  // namespace

std::optional<LoggedFrame> parseCandump(const std::string& line) {
  std::istringstream in(line);
  std::string stamp, channel, body;
  if (!(in >> stamp >> channel >> body)) return std::nullopt;
  if (stamp.size() < 3 || stamp.front() != '(' || stamp.back() != ')') return std::nullopt;
  LoggedFrame out;
  try {
    std::size_t used = 0;
    const std::string num = stamp.substr(1, stamp.size() - 2);
    out.time = std::stod(num, &used);
    if (used != num.size()) return std::nullopt;
  } catch (...) {
    return std::nullopt;
  }
  out.channel = channel;
  const auto hash = body.find('#');
  if (hash == std::string::npos || hash == 0 || hash > 3) return std::nullopt;
  unsigned id = 0;
  for (std::size_t i = 0; i < hash; ++i) {
    const int v = hexValue(body[i]);
    if (v < 0) return std::nullopt;
    id = id * 16 + static_cast<unsigned>(v);
  }
  if (id > 0x7FF) return std::nullopt;
  const std::string hex = body.substr(hash + 1);
  if (hex.size() % 2 != 0 || hex.size() > 16) return std::nullopt;
  out.frame.id = static_cast<uint16_t>(id);
  out.frame.dlc = static_cast<uint8_t>(hex.size() / 2);
  for (std::size_t i = 0; i < hex.size(); i += 2) {
    const int hi = hexValue(hex[i]), lo = hexValue(hex[i + 1]);
    if (hi < 0 || lo < 0) return std::nullopt;
    out.frame.data[i / 2] = static_cast<uint8_t>(hi * 16 + lo);
  }
  return out;
}

namespace {
const char* plcName(PlcCmd c) {
  switch (c) {
    case PlcCmd::Ready: return "READY";
    case PlcCmd::ConveyorRunning: return "CONVEYOR_RUNNING";
    case PlcCmd::AckDone: return "ACK_DONE";
    case PlcCmd::Refused: return "REFUSED";
    default: return "NONE";
  }
}
const char* agvName(AgvReq r) {
  switch (r) {
    case AgvReq::RequestLoad: return "REQUEST_LOAD";
    case AgvReq::RequestUnload: return "REQUEST_UNLOAD";
    case AgvReq::RollersRunning: return "ROLLERS_RUNNING";
    case AgvReq::TransferDone: return "TRANSFER_DONE";
    case AgvReq::Abort: return "ABORT";
    default: return "NONE";
  }
}
const char* fleetName(FleetCmd c) {
  switch (c) {
    case FleetCmd::Dispatch: return "DISPATCH";
    case FleetCmd::Resume: return "RESUME";
    case FleetCmd::Reset: return "RESET";
    default: return "NONE";
  }
}
}  // namespace

std::string describeFrame(const CanFrame& f) {
  char buf[160];
  switch (f.id) {
    case canid::kEStop:
      if (auto m = EStopStatus::decode(f)) {
        std::snprintf(buf, sizeof buf, "ESTOP ch1=%s ch2=%s reset=%d", m->ch1_closed ? "closed" : "OPEN",
                      m->ch2_closed ? "closed" : "OPEN", m->reset_pressed ? 1 : 0);
        return buf;
      }
      break;
    case canid::kDriveCommand:
      if (auto m = DriveCommand::decode(f)) {
        std::snprintf(buf, sizeof buf, "DRIVE_CMD left=%d mm/s right=%d mm/s enable=%d brake=%d ctr=%u",
                      m->left_mmps, m->right_mmps, m->enable ? 1 : 0, m->brake ? 1 : 0, m->counter);
        return buf;
      }
      return "DRIVE_CMD <CRC ERROR>";
    case canid::kWheelFeedback:
      if (auto m = WheelFeedback::decode(f)) {
        std::snprintf(buf, sizeof buf, "WHEEL_FB ticks=%d/%d speed=%d/%d mm/s", m->left_ticks, m->right_ticks,
                      m->left_mmps, m->right_mmps);
        return buf;
      }
      break;
    case canid::kImu:
      if (auto m = ImuData::decode(f)) {
        std::snprintf(buf, sizeof buf, "IMU yaw_rate=%d mrad/s", m->yaw_rate_mrad_s);
        return buf;
      }
      break;
    case canid::kSafetyState:
      if (auto m = SafetyStateMsg::decode(f)) {
        std::snprintf(buf, sizeof buf, "SAFETY state=%u stop_cat=%u reasons=0x%04X band=%u allowed=%u mm/s",
                      m->vehicle_state, m->stop_category, m->reasons, m->field_band, m->allowed_mmps);
        return buf;
      }
      break;
    case canid::kPlcToAgv:
      if (auto m = PlcToAgv::decode(f)) {
        std::snprintf(buf, sizeof buf, "PLC->AGV station=%u %s seq=%u", m->station, plcName(m->cmd), m->seq);
        return buf;
      }
      break;
    case canid::kAgvToPlc:
      if (auto m = AgvToPlc::decode(f)) {
        std::snprintf(buf, sizeof buf, "AGV->PLC station=%u %s seq=%u", m->station, agvName(m->req), m->seq);
        return buf;
      }
      break;
    case canid::kVehicleStatus:
      if (auto m = VehicleStatusMsg::decode(f)) {
        std::snprintf(buf, sizeof buf, "STATUS state=%u x=%.2f y=%.2f heading=%.3f jobs=%u", m->state,
                      m->x_cm / 100.0, m->y_cm / 100.0, m->heading_mrad / 1000.0, m->jobs_finished);
        return buf;
      }
      break;
    case canid::kFleetCommand:
      if (auto m = FleetCommand::decode(f)) {
        std::snprintf(buf, sizeof buf, "FLEET %s station=%u action=%u", fleetName(m->cmd), m->station,
                      static_cast<unsigned>(m->action));
        return buf;
      }
      break;
    case canid::kFleetHeartbeat:
    case canid::kVehicleHeartbeat:
      if (auto m = Heartbeat::decode(f)) {
        std::snprintf(buf, sizeof buf, "HEARTBEAT %s ctr=%u", f.id == canid::kFleetHeartbeat ? "fleet" : "vehicle",
                      m->counter);
        return buf;
      }
      break;
    case canid::kDiagnostic:
      if (auto m = DiagFrame::decode(f)) {
        std::snprintf(buf, sizeof buf, "DIAG code=0x%04X severity=%u %s count=%u", m->code, m->severity,
                      m->active ? "ACTIVE" : "cleared", m->count);
        return buf;
      }
      break;
    default:
      break;
  }
  std::snprintf(buf, sizeof buf, "UNKNOWN id=0x%03X dlc=%u", f.id, f.dlc);
  return buf;
}

}  // namespace tug
