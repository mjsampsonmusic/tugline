// controller.h - the onboard vehicle controller, run at 50 Hz.
//
// The controller sees the outside world only as CAN frames and serial bytes,
// exactly like the real vehicle would. Each step():
//   1. decodes inputs (e-stop, wheel feedback, gyro, fleet, PLC, scanner)
//   2. updates odometry and the safety monitors
//   3. runs the state machine and the current job (spin, drive, dock, transfer)
//   4. lets the safety layer limit or stop the motion
//   5. encodes outputs (drive command, safety state, status, diagnostics)
#pragma once

#include <string>
#include <vector>

#include "tugline/can.h"
#include "tugline/config.h"
#include "tugline/conveyor_handshake.h"
#include "tugline/diagnostics.h"
#include "tugline/map.h"
#include "tugline/motion.h"
#include "tugline/route_planner.h"
#include "tugline/safety.h"
#include "tugline/serial_link.h"
#include "tugline/state_machine.h"

namespace tug {

struct ControllerInputs {
  std::vector<CanFrame> frames;
  std::vector<uint8_t> serial;  // bytes from the safety scanner link
  bool load_present = false;    // onboard load sensor (digital input)
};

struct ControllerOutputs {
  std::vector<CanFrame> frames;
  bool rollers_on = false;  // onboard conveyor rollers (digital output)
};

enum class JobPhase { None, Spin, Drive, Settle, Transfer };
const char* jobPhaseName(JobPhase p);

class Controller {
 public:
  Controller(const VehicleConfig& cfg, MapData map);

  void setInitialPose(const Pose& pose);
  ControllerOutputs step(double t, const ControllerInputs& in);

  VehicleState state() const { return sm_.state(); }
  Pose estimatedPose() const { return odom_.pose(); }
  double vCmd() const { return v_cmd_; }
  double wCmd() const { return w_cmd_; }
  double vMeas() const { return v_meas_; }
  const SafetyDecision& safety() const { return decision_; }
  const Diagnostics& diagnostics() const { return diag_; }
  const DriveCommand& lastDrive() const { return drive_; }
  JobPhase jobPhase() const { return job_.active ? job_.phase : JobPhase::None; }
  ConveyorHandshake::Phase handshakePhase() const { return handshake_.phase(); }
  int jobsCompleted() const { return jobs_completed_; }
  int jobsFailed() const { return jobs_failed_; }
  const PathFollower& path() const { return follower_; }
  const VehicleConfig& config() const { return cfg_; }
  const MapData& map() const { return map_; }

  // Event log lines produced since the last call ("time CATEGORY detail").
  std::vector<std::string> takeEvents();

 private:
  struct Job {
    bool active = false;
    uint8_t station = 0;
    int node = -1;
    TransferAction action = TransferAction::None;
    JobPhase phase = JobPhase::None;
    double final_heading = 0.0;
    double settle_since = -1.0;
  };

  void decodeInputs(double t, const ControllerInputs& in, bool& wheel_fresh, WheelFeedback& wheel);
  void updateFaults(double t);
  void transition(StateEvent e, double t, const std::string& why = "");
  void startJob(uint8_t station, TransferAction action, double t);
  void finishJob(bool ok, double t, const std::string& why);
  bool tryFaultReset(double t);
  void runJob(double t, double dt, const PathStatus& ps);
  double navSpeed(const PathStatus& ps) const;
  void log(double t, const std::string& line);

  VehicleConfig cfg_;
  MapData map_;
  RoutePlanner planner_;
  SafetyMonitor safety_;
  DiffDrive diff_;
  PathFollower follower_;
  Odometry odom_;
  EStopMonitor estop_;
  SpeedMonitor speed_mon_;
  Diagnostics diag_;
  StateMachine sm_;
  ConveyorHandshake handshake_;
  SerialFrameDecoder scan_decoder_;

  std::vector<Vec2> scan_points_;
  bool have_scan_ = false;
  double boot_t0_ = -1.0;
  double last_scan_t_ = -kInf, last_wheel_t_ = -kInf, last_imu_t_ = -kInf, last_hb_t_ = -kInf;
  double last_crc_t_ = -kInf;
  uint32_t crc_errors_seen_ = 0;
  double v_meas_ = 0.0, yaw_rate_ = 0.0;
  double v_cmd_ = 0.0, w_cmd_ = 0.0;
  std::vector<FleetCommand> fleet_cmds_;
  SafetyDecision decision_;
  DriveCommand drive_;
  Job job_;
  int jobs_completed_ = 0;
  int jobs_failed_ = 0;
  uint8_t drive_counter_ = 0;
  uint8_t hb_counter_ = 0;
  uint32_t cycle_ = 0;
  std::vector<std::string> events_;
};

}  // namespace tug
