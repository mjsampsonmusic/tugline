#include "tugline/conveyor_handshake.h"

namespace tug {

const char* ConveyorHandshake::phaseName(Phase p) {
  switch (p) {
    case Phase::Idle: return "IDLE";
    case Phase::Requested: return "REQUESTED";
    case Phase::WaitConveyor: return "WAIT_CONVEYOR";
    case Phase::Transferring: return "TRANSFERRING";
    case Phase::DoneSent: return "DONE_SENT";
    case Phase::Complete: return "COMPLETE";
    case Phase::Failed: return "FAILED";
  }
  return "UNKNOWN";
}

bool ConveyorHandshake::inProgress() const {
  return phase_ == Phase::Requested || phase_ == Phase::WaitConveyor || phase_ == Phase::Transferring ||
         phase_ == Phase::DoneSent;
}

void ConveyorHandshake::reset() {
  phase_ = Phase::Idle;
  rollers_ = false;
  timed_out_ = false;
  refused_ = false;
  failure_.clear();
  pending_.reset();
  sensor_since_ = -1.0;
}

// Implements: SR-017
bool ConveyorHandshake::start(uint8_t station, TransferAction action, bool docked, bool standstill, double t) {
  if (inProgress() || action == TransferAction::None) return false;
  if (!docked || !standstill) return false;
  reset();
  station_ = station;
  action_ = action;
  ++seq_;
  phase_ = Phase::Requested;
  deadline_ = t + to_.ready_s;
  pending_ = message(action == TransferAction::Load ? AgvReq::RequestLoad : AgvReq::RequestUnload);
  return true;
}

void ConveyorHandshake::onPlcFrame(const PlcToAgv& msg, double t) {
  if (!inProgress() || msg.station != station_ || msg.seq != seq_) return;  // not ours, or stale
  if (msg.cmd == PlcCmd::Refused) {
    pending_ = fail(t, "PLC refused the transfer", false);
    refused_ = true;
    return;
  }
  if (phase_ == Phase::Requested && msg.cmd == PlcCmd::Ready) {
    rollers_ = true;
    phase_ = Phase::WaitConveyor;
    deadline_ = t + to_.conveyor_s;
    pending_ = message(AgvReq::RollersRunning);
  } else if (phase_ == Phase::WaitConveyor && msg.cmd == PlcCmd::ConveyorRunning) {
    phase_ = Phase::Transferring;
    deadline_ = t + to_.transfer_s;
    sensor_since_ = -1.0;
  } else if (phase_ == Phase::DoneSent && msg.cmd == PlcCmd::AckDone) {
    phase_ = Phase::Complete;
  }
}

// Implements: SR-018
std::optional<AgvToPlc> ConveyorHandshake::fail(double /*t*/, const std::string& why, bool timeout) {
  rollers_ = false;
  phase_ = Phase::Failed;
  timed_out_ = timeout;
  failure_ = why;
  return message(AgvReq::Abort);
}

std::optional<AgvToPlc> ConveyorHandshake::update(double t, bool load_present) {
  if (pending_) {
    auto out = pending_;
    pending_.reset();
    return out;
  }
  if (!inProgress()) return std::nullopt;
  if (phase_ == Phase::Transferring) {
    const bool target = action_ == TransferAction::Load ? load_present : !load_present;
    if (target) {
      if (sensor_since_ < 0.0) sensor_since_ = t;
      if (t - sensor_since_ >= to_.sensor_settle_s - 1e-9) {
        rollers_ = false;
        phase_ = Phase::DoneSent;
        deadline_ = t + to_.ack_s;
        return message(AgvReq::TransferDone);
      }
    } else {
      sensor_since_ = -1.0;
    }
  }
  if (t > deadline_) {
    const char* step = phase_ == Phase::Requested      ? "PLC did not answer the transfer request"
                       : phase_ == Phase::WaitConveyor ? "PLC did not start the conveyor"
                       : phase_ == Phase::Transferring ? "load sensor did not change in time"
                                                       : "PLC did not acknowledge the transfer";
    return fail(t, step, true);
  }
  return std::nullopt;
}

std::optional<AgvToPlc> ConveyorHandshake::abort(double t, const std::string& why) {
  if (!inProgress()) return std::nullopt;
  return fail(t, why, false);
}

}  // namespace tug
