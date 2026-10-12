// conveyor_handshake.h - load transfer between the vehicle's onboard rollers
// and a fixed conveyor run by a PLC, over CAN.
//
//   vehicle                         PLC
//   REQUEST_LOAD / REQUEST_UNLOAD  ->
//                                  <- READY
//   (rollers on) ROLLERS_RUNNING   ->
//                                  <- CONVEYOR_RUNNING
//   (load sensor changes, rollers off)
//   TRANSFER_DONE                  ->
//                                  <- ACK_DONE
//
// Every step has a timeout. On any timeout or refusal the rollers stop, the
// vehicle sends ABORT, and the transfer is marked failed. The vehicle may not
// move while a transfer is in progress.
#pragma once

#include <optional>
#include <string>

#include "tugline/can.h"

namespace tug {

struct HandshakeTimeouts {
  double ready_s = 3.0;
  double conveyor_s = 3.0;
  double transfer_s = 8.0;
  double ack_s = 3.0;
  double sensor_settle_s = 0.2;  // load sensor must hold its new state this long
};

class ConveyorHandshake {
 public:
  enum class Phase { Idle, Requested, WaitConveyor, Transferring, DoneSent, Complete, Failed };

  explicit ConveyorHandshake(HandshakeTimeouts timeouts = {}) : to_(timeouts) {}

  // Starts a transfer. Refused (returns false) unless the vehicle is docked
  // within tolerance and standing still.
  bool start(uint8_t station, TransferAction action, bool docked, bool standstill, double t);
  void onPlcFrame(const PlcToAgv& msg, double t);
  // Advances timers and the load sensor check. Returns a frame to send, if any.
  std::optional<AgvToPlc> update(double t, bool load_present);
  // Stops the rollers and tells the PLC to stop (used on e-stop).
  std::optional<AgvToPlc> abort(double t, const std::string& why);
  void reset();

  Phase phase() const { return phase_; }
  bool rollersOn() const { return rollers_; }
  bool inProgress() const;
  bool motionInhibited() const { return inProgress(); }
  bool timedOut() const { return timed_out_; }
  bool refused() const { return refused_; }
  const std::string& failure() const { return failure_; }
  static const char* phaseName(Phase p);

 private:
  AgvToPlc message(AgvReq req) const { return AgvToPlc{station_, req, seq_}; }
  std::optional<AgvToPlc> fail(double t, const std::string& why, bool timeout);

  HandshakeTimeouts to_;
  Phase phase_ = Phase::Idle;
  uint8_t station_ = 0;
  TransferAction action_ = TransferAction::None;
  uint8_t seq_ = 0;
  double deadline_ = 0.0;
  double sensor_since_ = -1.0;
  bool rollers_ = false;
  bool timed_out_ = false;
  bool refused_ = false;
  std::string failure_;
  std::optional<AgvToPlc> pending_;
};

}  // namespace tug
