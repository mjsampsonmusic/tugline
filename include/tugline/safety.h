// safety.h - the vehicle's safety functions.
//
//   FieldSet          protective and warning fields sized from stopping distance
//   ObstacleDetector  turns a scan into clusters and checks them against fields
//   EStopMonitor      dual-channel emergency stop with latch and reset
//   SpeedMonitor      speed ramp monitoring and drive following error
//   SafetyMonitor     combines all of the above into one decision per cycle
//
// The requirement each function implements is tagged "Implements: SR-xxx"
// and listed in docs/safety/requirements.md.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "tugline/can.h"
#include "tugline/config.h"
#include "tugline/geometry.h"
#include "tugline/map.h"

namespace tug {

enum class StopKind : uint8_t { None, Protective, FaultStop, Emergency };

// Stop category as reported on the bus: 0 (immediate), 1 (controlled then
// power off), 2 (controlled, power kept), 3 means no stop.
uint8_t stopCategory(StopKind k);
const char* stopKindName(StopKind k);

namespace reason {
constexpr uint16_t kFieldProtective = 1u << 0;
constexpr uint16_t kFieldWarning = 1u << 1;
constexpr uint16_t kZoneLimit = 1u << 2;
constexpr uint16_t kNoEntry = 1u << 3;
constexpr uint16_t kEStop = 1u << 4;
constexpr uint16_t kScanStale = 1u << 5;
constexpr uint16_t kCommsLost = 1u << 6;
constexpr uint16_t kOverspeed = 1u << 7;
constexpr uint16_t kFault = 1u << 8;
constexpr uint16_t kRotationBlocked = 1u << 9;
constexpr uint16_t kResumeHold = 1u << 10;
}  // namespace reason

std::string describeReasons(uint16_t reasons);

struct FieldBand {
  double v_top = 0.0;
  double protective_length = 0.0;  // measured forward from the front bumper
  double warning_length = 0.0;
};

class FieldSet {
 public:
  explicit FieldSet(const VehicleConfig& cfg);

  // Reaction distance plus braking distance.
  static double stoppingDistance(double v, double reaction_time, double decel);

  const std::vector<FieldBand>& bands() const { return bands_; }
  int bandFor(double speed) const;
  bool inProtective(int band, Vec2 p) const;  // p in the vehicle frame
  bool inWarning(int band, Vec2 p) const;
  double front() const { return front_; }
  double halfWidth() const { return half_width_; }

 private:
  bool inBox(double length, Vec2 p) const;
  std::vector<FieldBand> bands_;
  double front_ = 0.0;
  double half_width_ = 0.0;
};

struct Detection {
  int clusters = 0;
  int noise_points = 0;
  std::vector<bool> protective_hit;  // per band
  std::vector<bool> warning_hit;
  double nearest_ahead = kInf;  // closest object in the travel corridor, from the bumper
  double nearest_any = kInf;    // closest object in any direction, from the vehicle center
};

class ObstacleDetector {
 public:
  explicit ObstacleDetector(const SafetyConfig& cfg) : cfg_(cfg) {}
  // points: scan returns in the vehicle frame, in beam order.
  Detection evaluate(const std::vector<Vec2>& points, const FieldSet& fields) const;

  // Multiple sampling: a field counts as violated only if it was violated in
  // both of the last two scans. Single-scan flickers (dust, reflections) drop out.
  static Detection confirm(const Detection& older, const Detection& newer);

 private:
  SafetyConfig cfg_;
};

class EStopMonitor {
 public:
  explicit EStopMonitor(const SafetyConfig& cfg) : cfg_(cfg) {}
  void onFrame(const EStopStatus& status, double t);
  void update(double t);

  bool stopActive() const { return latched_ || pressed_; }
  bool latched() const { return latched_; }
  bool pressed() const { return pressed_; }
  bool discrepancy() const { return discrepancy_; }
  bool signalLost() const { return lost_; }
  bool everReceived() const { return last_frame_t_ >= 0.0; }

 private:
  SafetyConfig cfg_;
  EStopStatus status_{};
  double last_frame_t_ = -1.0;
  bool prev_reset_ = false;
  bool reset_edge_ = false;
  bool pressed_ = true;
  bool latched_ = false;
  bool lost_ = false;
  bool discrepancy_ = false;
  bool need_both_open_ = false;
  double discrepancy_since_ = -1.0;
};

class SpeedMonitor {
 public:
  explicit SpeedMonitor(const SafetyConfig& cfg) : cfg_(cfg) {}
  // allowed: the speed limit the safety layer gave last cycle.
  // braking: drives disabled and brakes applied (following error not checked).
  // feedback_valid: false while wheel feedback is stale; checks pause rather
  // than judge a speed reading that is no longer current.
  void update(double dt, double allowed, double v_meas, double v_cmd, bool braking, bool feedback_valid = true);
  void reset();
  bool overspeed() const { return overspeed_; }
  bool trackingFault() const { return tracking_; }
  double envelope() const { return envelope_; }

 private:
  SafetyConfig cfg_;
  bool initialized_ = false;
  double envelope_ = 0.0;
  double over_time_ = 0.0;
  double track_time_ = 0.0;
  bool overspeed_ = false;
  bool tracking_ = false;
};

struct SafetyInputs {
  double t = 0.0;
  const std::vector<Vec2>* scan = nullptr;  // newest valid scan, vehicle frame
  bool new_scan = false;                    // scan arrived this cycle
  double scan_age = kInf;
  double heartbeat_age = kInf;
  bool estop_active = false;
  bool overspeed = false;
  bool critical_fault = false;
  double v_meas = 0.0;
  double v_cmd = 0.0;
  Pose pose;
  bool rotating = false;  // turning in place: the rotation check replaces the forward fields
};

struct SafetyDecision {
  StopKind stop = StopKind::None;
  double allowed_speed = 0.0;
  uint16_t reasons = 0;
  int band = 0;
  double zone_limit = kInf;
  double nearest_ahead = kInf;
  double nearest_any = kInf;
};

class SafetyMonitor {
 public:
  SafetyMonitor(const VehicleConfig& cfg, const MapData& map);
  SafetyDecision evaluate(const SafetyInputs& in);
  const FieldSet& fields() const { return fields_; }

  // Highest speed that can still slow to each zone limit ahead, by sampling
  // the corridor in front of the bumper. Sets no_entry_close when a no-entry
  // zone is closer than the vehicle could stop for from any speed.
  double zoneEnvelope(const Pose& pose, bool& no_entry_close) const;

 private:
  VehicleConfig cfg_;
  const MapData& map_;
  FieldSet fields_;
  ObstacleDetector detector_;
  bool have_detection_ = false;
  Detection last_raw_;
  Detection confirmed_;
  double last_protective_t_ = -kInf;
};

}  // namespace tug
