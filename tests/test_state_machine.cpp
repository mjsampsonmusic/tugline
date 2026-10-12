#include <gtest/gtest.h>

#include <map>

#include "tugline/state_machine.h"

using namespace tug;
using S = VehicleState;
using E = StateEvent;

namespace {
// The documented transition table (README, "Vehicle states"). Every pair not
// listed here must be rejected.
const std::map<std::pair<S, E>, S>& expectedTable() {
  static const std::map<std::pair<S, E>, S> t = {
      {{S::Boot, E::SelfTestPassed}, S::Idle},
      {{S::Boot, E::SelfTestFailed}, S::Fault},
      {{S::Boot, E::EStop}, S::EStop},
      {{S::Idle, E::JobStarted}, S::Auto},
      {{S::Idle, E::Resume}, S::Auto},
      {{S::Idle, E::EStop}, S::EStop},
      {{S::Idle, E::CriticalFault}, S::Fault},
      {{S::Auto, E::JobFinished}, S::Idle},
      {{S::Auto, E::ProtectiveStop}, S::ProtectiveStop},
      {{S::Auto, E::EStop}, S::EStop},
      {{S::Auto, E::CriticalFault}, S::Fault},
      {{S::ProtectiveStop, E::StopCleared}, S::Auto},
      {{S::ProtectiveStop, E::JobFinished}, S::Idle},
      {{S::ProtectiveStop, E::EStop}, S::EStop},
      {{S::ProtectiveStop, E::CriticalFault}, S::Fault},
      {{S::EStop, E::EStopReset}, S::Idle},
      {{S::Fault, E::FaultReset}, S::Idle},
      {{S::Fault, E::EStop}, S::EStop},
  };
  return t;
}
}  // namespace

TEST(StateMachine, EveryStateEventPairMatchesTheDocumentedTable) {
  int allowed = 0;
  for (int s = 0; s <= static_cast<int>(S::Fault); ++s) {
    for (int e = 0; e <= static_cast<int>(E::Resume); ++e) {
      const auto from = static_cast<S>(s);
      const auto ev = static_cast<E>(e);
      const auto got = StateMachine::next(from, ev);
      const auto it = expectedTable().find({from, ev});
      if (it == expectedTable().end()) {
        EXPECT_FALSE(got) << stateName(from) << " + " << eventName(ev) << " should be rejected";
      } else {
        ++allowed;
        ASSERT_TRUE(got) << stateName(from) << " + " << eventName(ev);
        EXPECT_EQ(*got, it->second);
      }
    }
  }
  EXPECT_EQ(allowed, static_cast<int>(expectedTable().size()));
}

TEST(StateMachine, EStopIsReachableFromEveryOperatingState) {
  for (S s : {S::Boot, S::Idle, S::Auto, S::ProtectiveStop, S::Fault})
    EXPECT_EQ(StateMachine::next(s, E::EStop), S::EStop) << stateName(s);
}

TEST(StateMachine, OnlyAResetLeavesEStop) {
  for (int e = 0; e <= static_cast<int>(E::Resume); ++e) {
    const auto ev = static_cast<E>(e);
    if (ev == E::EStopReset) continue;
    EXPECT_FALSE(StateMachine::next(S::EStop, ev)) << eventName(ev);
  }
}

TEST(StateMachine, RejectedEventLeavesStateUnchanged) {
  StateMachine sm;
  EXPECT_FALSE(sm.handle(E::JobStarted));  // cannot start a job during boot
  EXPECT_EQ(sm.state(), S::Boot);
  EXPECT_EQ(sm.rejected(), 1u);
  EXPECT_TRUE(sm.handle(E::SelfTestPassed));
  EXPECT_TRUE(sm.handle(E::JobStarted));
  EXPECT_EQ(sm.state(), S::Auto);
}

TEST(StateMachine, NamesRoundTrip) {
  for (int s = 0; s <= static_cast<int>(S::Fault); ++s) {
    const auto st = static_cast<S>(s);
    EXPECT_EQ(stateFromName(stateName(st)), st);
  }
  EXPECT_FALSE(stateFromName("FLYING"));
}
