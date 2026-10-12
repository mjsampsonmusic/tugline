// state_machine.h - vehicle state management.
//
// Every allowed transition is one row in a table (see state_machine.cpp and
// the README). Anything not in the table is rejected and leaves the
// state unchanged, so a stray event can never move the vehicle into a state
// nobody designed for.
#pragma once

#include <cstdint>
#include <optional>
#include <string>

namespace tug {

enum class VehicleState : uint8_t { Boot = 0, Idle = 1, Auto = 2, ProtectiveStop = 3, EStop = 4, Fault = 5 };

enum class StateEvent : uint8_t {
  SelfTestPassed,
  SelfTestFailed,
  JobStarted,
  JobFinished,
  ProtectiveStop,
  StopCleared,
  EStop,
  EStopReset,
  CriticalFault,
  FaultReset,
  Resume,
};

const char* stateName(VehicleState s);
const char* eventName(StateEvent e);
std::optional<VehicleState> stateFromName(const std::string& name);

class StateMachine {
 public:
  static std::optional<VehicleState> next(VehicleState from, StateEvent e);

  VehicleState state() const { return state_; }
  // Applies the event. Returns false (state unchanged) if it is not allowed.
  bool handle(StateEvent e);
  uint32_t rejected() const { return rejected_; }

 private:
  VehicleState state_ = VehicleState::Boot;
  uint32_t rejected_ = 0;
};

}  // namespace tug
