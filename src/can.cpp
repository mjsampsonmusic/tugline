#include "tugline/can.h"

#include <algorithm>
#include <cmath>

namespace tug {

bool CanFrame::operator==(const CanFrame& o) const {
  if (id != o.id || dlc != o.dlc) return false;
  return std::equal(data.begin(), data.begin() + dlc, o.data.begin());
}

uint8_t crc8J1850(const uint8_t* data, std::size_t len) {
  uint8_t crc = 0xFF;
  for (std::size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (int b = 0; b < 8; ++b) {
      crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0x1D) : static_cast<uint8_t>(crc << 1);
    }
  }
  return static_cast<uint8_t>(crc ^ 0xFF);
}

void putU16(uint8_t* p, uint16_t v) {
  p[0] = static_cast<uint8_t>(v & 0xFF);
  p[1] = static_cast<uint8_t>(v >> 8);
}
uint16_t getU16(const uint8_t* p) { return static_cast<uint16_t>(p[0] | (p[1] << 8)); }
void putI16(uint8_t* p, int16_t v) { putU16(p, static_cast<uint16_t>(v)); }
int16_t getI16(const uint8_t* p) { return static_cast<int16_t>(getU16(p)); }

int16_t toI16(double v) {
  if (std::isnan(v)) return 0;
  const double r = std::round(v);
  return static_cast<int16_t>(std::clamp(r, -32768.0, 32767.0));
}

namespace {
CanFrame makeFrame(uint16_t id, uint8_t dlc) {
  CanFrame f;
  f.id = id;
  f.dlc = dlc;
  return f;
}
bool shapeOk(const CanFrame& f, uint16_t id, uint8_t dlc) { return f.id == id && f.dlc == dlc; }
}  // namespace

CanFrame EStopStatus::encode() const {
  CanFrame f = makeFrame(canid::kEStop, 2);
  f.data[0] = static_cast<uint8_t>((ch1_closed ? 1 : 0) | (ch2_closed ? 2 : 0) | (reset_pressed ? 4 : 0));
  f.data[1] = counter;
  return f;
}
std::optional<EStopStatus> EStopStatus::decode(const CanFrame& f) {
  if (!shapeOk(f, canid::kEStop, 2)) return std::nullopt;
  EStopStatus m;
  m.ch1_closed = f.data[0] & 1;
  m.ch2_closed = f.data[0] & 2;
  m.reset_pressed = f.data[0] & 4;
  m.counter = f.data[1];
  return m;
}

// Implements: SR-022
CanFrame DriveCommand::encode() const {
  CanFrame f = makeFrame(canid::kDriveCommand, 8);
  putI16(&f.data[0], left_mmps);
  putI16(&f.data[2], right_mmps);
  f.data[4] = static_cast<uint8_t>((enable ? 1 : 0) | (brake ? 2 : 0));
  f.data[5] = counter;
  f.data[6] = 0;
  f.data[7] = crc8J1850(f.data.data(), 7);
  return f;
}
std::optional<DriveCommand> DriveCommand::decode(const CanFrame& f) {
  if (!shapeOk(f, canid::kDriveCommand, 8)) return std::nullopt;
  if (crc8J1850(f.data.data(), 7) != f.data[7]) return std::nullopt;
  DriveCommand m;
  m.left_mmps = getI16(&f.data[0]);
  m.right_mmps = getI16(&f.data[2]);
  m.enable = f.data[4] & 1;
  m.brake = f.data[4] & 2;
  m.counter = f.data[5];
  return m;
}

CanFrame WheelFeedback::encode() const {
  CanFrame f = makeFrame(canid::kWheelFeedback, 8);
  putI16(&f.data[0], left_ticks);
  putI16(&f.data[2], right_ticks);
  putI16(&f.data[4], left_mmps);
  putI16(&f.data[6], right_mmps);
  return f;
}
std::optional<WheelFeedback> WheelFeedback::decode(const CanFrame& f) {
  if (!shapeOk(f, canid::kWheelFeedback, 8)) return std::nullopt;
  WheelFeedback m;
  m.left_ticks = getI16(&f.data[0]);
  m.right_ticks = getI16(&f.data[2]);
  m.left_mmps = getI16(&f.data[4]);
  m.right_mmps = getI16(&f.data[6]);
  return m;
}

CanFrame ImuData::encode() const {
  CanFrame f = makeFrame(canid::kImu, 3);
  putI16(&f.data[0], yaw_rate_mrad_s);
  f.data[2] = counter;
  return f;
}
std::optional<ImuData> ImuData::decode(const CanFrame& f) {
  if (!shapeOk(f, canid::kImu, 3)) return std::nullopt;
  ImuData m;
  m.yaw_rate_mrad_s = getI16(&f.data[0]);
  m.counter = f.data[2];
  return m;
}

CanFrame SafetyStateMsg::encode() const {
  CanFrame f = makeFrame(canid::kSafetyState, 7);
  f.data[0] = vehicle_state;
  f.data[1] = stop_category;
  putU16(&f.data[2], reasons);
  f.data[4] = field_band;
  putU16(&f.data[5], allowed_mmps);
  return f;
}
std::optional<SafetyStateMsg> SafetyStateMsg::decode(const CanFrame& f) {
  if (!shapeOk(f, canid::kSafetyState, 7)) return std::nullopt;
  SafetyStateMsg m;
  m.vehicle_state = f.data[0];
  m.stop_category = f.data[1];
  m.reasons = getU16(&f.data[2]);
  m.field_band = f.data[4];
  m.allowed_mmps = getU16(&f.data[5]);
  return m;
}

CanFrame PlcToAgv::encode() const {
  CanFrame f = makeFrame(canid::kPlcToAgv, 3);
  f.data[0] = station;
  f.data[1] = static_cast<uint8_t>(cmd);
  f.data[2] = seq;
  return f;
}
std::optional<PlcToAgv> PlcToAgv::decode(const CanFrame& f) {
  if (!shapeOk(f, canid::kPlcToAgv, 3) || f.data[1] > 4) return std::nullopt;
  return PlcToAgv{f.data[0], static_cast<PlcCmd>(f.data[1]), f.data[2]};
}

CanFrame AgvToPlc::encode() const {
  CanFrame f = makeFrame(canid::kAgvToPlc, 3);
  f.data[0] = station;
  f.data[1] = static_cast<uint8_t>(req);
  f.data[2] = seq;
  return f;
}
std::optional<AgvToPlc> AgvToPlc::decode(const CanFrame& f) {
  if (!shapeOk(f, canid::kAgvToPlc, 3) || f.data[1] > 5) return std::nullopt;
  return AgvToPlc{f.data[0], static_cast<AgvReq>(f.data[1]), f.data[2]};
}

CanFrame VehicleStatusMsg::encode() const {
  CanFrame f = makeFrame(canid::kVehicleStatus, 8);
  f.data[0] = state;
  putI16(&f.data[1], x_cm);
  putI16(&f.data[3], y_cm);
  putI16(&f.data[5], heading_mrad);
  f.data[7] = jobs_finished;
  return f;
}
std::optional<VehicleStatusMsg> VehicleStatusMsg::decode(const CanFrame& f) {
  if (!shapeOk(f, canid::kVehicleStatus, 8)) return std::nullopt;
  VehicleStatusMsg m;
  m.state = f.data[0];
  m.x_cm = getI16(&f.data[1]);
  m.y_cm = getI16(&f.data[3]);
  m.heading_mrad = getI16(&f.data[5]);
  m.jobs_finished = f.data[7];
  return m;
}

CanFrame FleetCommand::encode() const {
  CanFrame f = makeFrame(canid::kFleetCommand, 3);
  f.data[0] = static_cast<uint8_t>(cmd);
  f.data[1] = station;
  f.data[2] = static_cast<uint8_t>(action);
  return f;
}
std::optional<FleetCommand> FleetCommand::decode(const CanFrame& f) {
  if (!shapeOk(f, canid::kFleetCommand, 3) || f.data[0] > 3 || f.data[2] > 2) return std::nullopt;
  return FleetCommand{static_cast<FleetCmd>(f.data[0]), f.data[1], static_cast<TransferAction>(f.data[2])};
}

CanFrame Heartbeat::encode() const {
  CanFrame f = makeFrame(id, 1);
  f.data[0] = counter;
  return f;
}
std::optional<Heartbeat> Heartbeat::decode(const CanFrame& f) {
  if ((f.id != canid::kFleetHeartbeat && f.id != canid::kVehicleHeartbeat) || f.dlc != 1) return std::nullopt;
  return Heartbeat{f.id, f.data[0]};
}

CanFrame DiagFrame::encode() const {
  CanFrame f = makeFrame(canid::kDiagnostic, 6);
  putU16(&f.data[0], code);
  f.data[2] = severity;
  f.data[3] = active ? 1 : 0;
  putU16(&f.data[4], count);
  return f;
}
std::optional<DiagFrame> DiagFrame::decode(const CanFrame& f) {
  if (!shapeOk(f, canid::kDiagnostic, 6)) return std::nullopt;
  DiagFrame m;
  m.code = getU16(&f.data[0]);
  m.severity = f.data[2];
  m.active = f.data[3] != 0;
  m.count = getU16(&f.data[4]);
  return m;
}

}  // namespace tug
