#include <gtest/gtest.h>

#include "tugline/safety.h"

using namespace tug;

namespace {
class EStopTest : public ::testing::Test {
 protected:
  // Sends one frame and updates, 20 ms apart.
  void tick(bool ch1, bool ch2, bool reset = false) {
    t_ += 0.02;
    m_.onFrame(EStopStatus{ch1, ch2, reset, ctr_++}, t_);
    m_.update(t_);
  }
  void press() { tick(false, false); }
  void release() { tick(true, true); }
  void resetPulse() {
    tick(true, true, true);
    tick(true, true, false);
  }
  SafetyConfig cfg_;
  EStopMonitor m_{cfg_};
  double t_ = 0.0;
  uint8_t ctr_ = 0;
};
}  // namespace

TEST_F(EStopTest, HoldsWithoutLatchingBeforeFirstFrame) {
  m_.update(0.0);
  EXPECT_TRUE(m_.stopActive());
  EXPECT_FALSE(m_.latched());
  EXPECT_FALSE(m_.everReceived());
}

TEST_F(EStopTest, HealthyCircuitAllowsMotion) {
  release();
  EXPECT_FALSE(m_.stopActive());
}

// Verifies: SR-009, SR-010
TEST_F(EStopTest, PressLatchesUntilReleasedAndReset) {
  release();
  press();
  EXPECT_TRUE(m_.stopActive());
  EXPECT_TRUE(m_.latched());
  release();
  EXPECT_TRUE(m_.stopActive()) << "releasing the button alone must not clear the stop";
  resetPulse();
  EXPECT_FALSE(m_.stopActive());
}

// Verifies: SR-010
TEST_F(EStopTest, ResetWhilePressedIsIgnored) {
  release();
  press();
  tick(false, false, true);
  tick(false, false, false);
  release();
  EXPECT_TRUE(m_.stopActive());
  resetPulse();
  EXPECT_FALSE(m_.stopActive());
}

// Verifies: SR-010
TEST_F(EStopTest, ResetNeedsARisingEdge) {
  release();
  press();
  tick(false, false, true);  // reset held down while still pressed
  tick(true, true, true);    // released with reset still held: no new edge
  tick(true, true, true);
  EXPECT_TRUE(m_.stopActive());
  tick(true, true, false);
  tick(true, true, true);
  EXPECT_FALSE(m_.stopActive());
}

// Verifies: SR-011
TEST_F(EStopTest, ShortDisagreementIsNotADiscrepancy) {
  release();
  tick(false, true);  // 20 ms
  tick(false, true);  // 40 ms
  EXPECT_FALSE(m_.discrepancy());
  EXPECT_TRUE(m_.stopActive());  // still treated as pressed
}

// Verifies: SR-011
TEST_F(EStopTest, DiscrepancyNeedsBothChannelsToCycleBeforeReset) {
  release();
  for (int i = 0; i < 4; ++i) tick(false, true);  // 80 ms of disagreement
  EXPECT_TRUE(m_.discrepancy());
  release();
  resetPulse();
  EXPECT_TRUE(m_.stopActive()) << "reset must be refused until both channels have opened together";
  press();
  release();
  resetPulse();
  EXPECT_FALSE(m_.stopActive());
  EXPECT_FALSE(m_.discrepancy());
}

// Verifies: SR-012
TEST_F(EStopTest, SignalLossCountsAsPressed) {
  release();
  t_ += 0.15;  // no frames for 150 ms
  m_.update(t_);
  EXPECT_TRUE(m_.signalLost());
  EXPECT_TRUE(m_.stopActive());
  EXPECT_TRUE(m_.latched());
  release();
  EXPECT_FALSE(m_.signalLost());
  EXPECT_TRUE(m_.stopActive());
  resetPulse();
  EXPECT_FALSE(m_.stopActive());
}

// Verifies: SR-012
TEST_F(EStopTest, SignalJustInsideTimeoutIsFine) {
  release();
  t_ += 0.09;
  m_.update(t_);
  EXPECT_FALSE(m_.signalLost());
  EXPECT_FALSE(m_.stopActive());
}
