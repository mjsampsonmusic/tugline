// can.h - CAN 2.0A frames and the vehicle's message set.
//
// Every message has an encode() and a decode(). decode() returns nothing when
// the ID, length, or checksum is wrong, so a bad frame can never be mistaken
// for a good one. Byte layouts are listed in the README (CAN messages).
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace tug {

struct CanFrame {
  uint16_t id = 0;  // 11-bit identifier; lower IDs win bus arbitration.
  uint8_t dlc = 0;  // data length, 0..8
  std::array<uint8_t, 8> data{};

  bool operator==(const CanFrame& o) const;
};

namespace canid {
constexpr uint16_t kEStop = 0x010;            // safety I/O -> controller
constexpr uint16_t kSafetyState = 0x080;      // controller -> bus
constexpr uint16_t kDriveCommand = 0x100;     // controller -> wheel drives
constexpr uint16_t kWheelFeedback = 0x180;    // wheel drives -> controller
constexpr uint16_t kImu = 0x190;              // gyro -> controller
constexpr uint16_t kPlcToAgv = 0x300;         // conveyor PLC -> vehicle
constexpr uint16_t kAgvToPlc = 0x301;         // vehicle -> conveyor PLC
constexpr uint16_t kVehicleStatus = 0x400;    // vehicle -> fleet manager
constexpr uint16_t kFleetCommand = 0x500;     // fleet manager -> vehicle
constexpr uint16_t kFleetHeartbeat = 0x700;   // fleet manager -> vehicle
constexpr uint16_t kVehicleHeartbeat = 0x701; // vehicle -> fleet manager
constexpr uint16_t kDiagnostic = 0x7E0;       // vehicle -> service tools
}  // namespace canid

// CRC-8 SAE J1850 (poly 0x1D, init 0xFF, final XOR 0xFF).
uint8_t crc8J1850(const uint8_t* data, std::size_t len);

void putI16(uint8_t* p, int16_t v);
int16_t getI16(const uint8_t* p);
void putU16(uint8_t* p, uint16_t v);
uint16_t getU16(const uint8_t* p);

// Saturating conversion used by every encoder (no wraparound on overflow).
int16_t toI16(double v);

// Dual-channel emergency stop circuit. "Closed" means not pressed and healthy.
struct EStopStatus {
  bool ch1_closed = true;
  bool ch2_closed = true;
  bool reset_pressed = false;
  uint8_t counter = 0;
  CanFrame encode() const;
  static std::optional<EStopStatus> decode(const CanFrame& f);
};

// Wheel speed setpoints. Carries a rolling counter and CRC-8 so the drive can
// reject corrupted or repeated frames.
struct DriveCommand {
  int16_t left_mmps = 0;
  int16_t right_mmps = 0;
  bool enable = false;
  bool brake = true;
  uint8_t counter = 0;
  CanFrame encode() const;
  static std::optional<DriveCommand> decode(const CanFrame& f);
};

struct WheelFeedback {
  int16_t left_ticks = 0;  // encoder ticks since the previous frame
  int16_t right_ticks = 0;
  int16_t left_mmps = 0;
  int16_t right_mmps = 0;
  CanFrame encode() const;
  static std::optional<WheelFeedback> decode(const CanFrame& f);
};

struct ImuData {
  int16_t yaw_rate_mrad_s = 0;
  uint8_t counter = 0;
  CanFrame encode() const;
  static std::optional<ImuData> decode(const CanFrame& f);
};

struct SafetyStateMsg {
  uint8_t vehicle_state = 0;
  uint8_t stop_category = 0;
  uint16_t reasons = 0;
  uint8_t field_band = 0;
  uint16_t allowed_mmps = 0;
  CanFrame encode() const;
  static std::optional<SafetyStateMsg> decode(const CanFrame& f);
};

enum class PlcCmd : uint8_t { None = 0, Ready = 1, ConveyorRunning = 2, AckDone = 3, Refused = 4 };
enum class AgvReq : uint8_t {
  None = 0, RequestLoad = 1, RequestUnload = 2, RollersRunning = 3, TransferDone = 4, Abort = 5
};

struct PlcToAgv {
  uint8_t station = 0;
  PlcCmd cmd = PlcCmd::None;
  uint8_t seq = 0;
  CanFrame encode() const;
  static std::optional<PlcToAgv> decode(const CanFrame& f);
};

struct AgvToPlc {
  uint8_t station = 0;
  AgvReq req = AgvReq::None;
  uint8_t seq = 0;
  CanFrame encode() const;
  static std::optional<AgvToPlc> decode(const CanFrame& f);
};

struct VehicleStatusMsg {
  uint8_t state = 0;
  int16_t x_cm = 0;
  int16_t y_cm = 0;
  int16_t heading_mrad = 0;
  uint8_t jobs_finished = 0;  // completed + failed, wraps at 256
  CanFrame encode() const;
  static std::optional<VehicleStatusMsg> decode(const CanFrame& f);
};

enum class FleetCmd : uint8_t { None = 0, Dispatch = 1, Resume = 2, Reset = 3 };
enum class TransferAction : uint8_t { None = 0, Load = 1, Unload = 2 };

struct FleetCommand {
  FleetCmd cmd = FleetCmd::None;
  uint8_t station = 0;
  TransferAction action = TransferAction::None;
  CanFrame encode() const;
  static std::optional<FleetCommand> decode(const CanFrame& f);
};

struct Heartbeat {
  uint16_t id = canid::kFleetHeartbeat;
  uint8_t counter = 0;
  CanFrame encode() const;
  static std::optional<Heartbeat> decode(const CanFrame& f);
};

struct DiagFrame {
  uint16_t code = 0;
  uint8_t severity = 0;
  bool active = false;
  uint16_t count = 0;
  CanFrame encode() const;
  static std::optional<DiagFrame> decode(const CanFrame& f);
};

}  // namespace tug
