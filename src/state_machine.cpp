#include "tugline/state_machine.h"

namespace tug {

namespace {
struct Transition {
  VehicleState from;
  StateEvent event;
  VehicleState to;
};

using S = VehicleState;
using E = StateEvent;

constexpr Transition kTable[] = {
    {S::Boot, E::SelfTestPassed, S::Idle},
    {S::Boot, E::SelfTestFailed, S::Fault},
    {S::Boot, E::EStop, S::EStop},

    {S::Idle, E::JobStarted, S::Auto},
    {S::Idle, E::Resume, S::Auto},
    {S::Idle, E::EStop, S::EStop},
    {S::Idle, E::CriticalFault, S::Fault},

    {S::Auto, E::JobFinished, S::Idle},
    {S::Auto, E::ProtectiveStop, S::ProtectiveStop},
    {S::Auto, E::EStop, S::EStop},
    {S::Auto, E::CriticalFault, S::Fault},

    {S::ProtectiveStop, E::StopCleared, S::Auto},
    {S::ProtectiveStop, E::JobFinished, S::Idle},
    {S::ProtectiveStop, E::EStop, S::EStop},
    {S::ProtectiveStop, E::CriticalFault, S::Fault},

    {S::EStop, E::EStopReset, S::Idle},

    {S::Fault, E::FaultReset, S::Idle},
    {S::Fault, E::EStop, S::EStop},
};
}  // namespace

const char* stateName(VehicleState s) {
  switch (s) {
    case S::Boot: return "BOOT";
    case S::Idle: return "IDLE";
    case S::Auto: return "AUTO";
    case S::ProtectiveStop: return "PROTECTIVE_STOP";
    case S::EStop: return "ESTOP";
    case S::Fault: return "FAULT";
  }
  return "UNKNOWN";
}

const char* eventName(StateEvent e) {
  switch (e) {
    case E::SelfTestPassed: return "SELF_TEST_PASSED";
    case E::SelfTestFailed: return "SELF_TEST_FAILED";
    case E::JobStarted: return "JOB_STARTED";
    case E::JobFinished: return "JOB_FINISHED";
    case E::ProtectiveStop: return "PROTECTIVE_STOP";
    case E::StopCleared: return "STOP_CLEARED";
    case E::EStop: return "ESTOP";
    case E::EStopReset: return "ESTOP_RESET";
    case E::CriticalFault: return "CRITICAL_FAULT";
    case E::FaultReset: return "FAULT_RESET";
    case E::Resume: return "RESUME";
  }
  return "UNKNOWN";
}

std::optional<VehicleState> stateFromName(const std::string& name) {
  for (int i = 0; i <= static_cast<int>(S::Fault); ++i) {
    const auto s = static_cast<VehicleState>(i);
    if (name == stateName(s)) return s;
  }
  return std::nullopt;
}

std::optional<VehicleState> StateMachine::next(VehicleState from, StateEvent e) {
  for (const Transition& t : kTable)
    if (t.from == from && t.event == e) return t.to;
  return std::nullopt;
}

bool StateMachine::handle(StateEvent e) {
  const auto to = next(state_, e);
  if (!to) {
    ++rejected_;
    return false;
  }
  state_ = *to;
  return true;
}

}  // namespace tug
