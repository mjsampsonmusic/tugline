#include <gtest/gtest.h>

#include "tugline/safety.h"

using namespace tug;

namespace {
constexpr double kDt = 0.02;
}

// Verifies: SR-015
TEST(SpeedMonitor, LegitimateStopIsNotOverspeed) {
  SafetyConfig cfg;
  SpeedMonitor m(cfg);
  double v = 1.5, lagged = 1.5;
  for (int i = 0; i < 20; ++i) m.update(kDt, 1.5, v, v, false);
  // Allowed speed drops to zero; the vehicle brakes at the protective rate
  // with a 50 ms drive lag.
  for (int i = 0; i < 150; ++i) {
    v = std::max(0.0, v - cfg.protective_decel * kDt);
    lagged += (v - lagged) * kDt / 0.05;
    m.update(kDt, 0.0, lagged, v, false);
  }
  EXPECT_FALSE(m.overspeed());
  EXPECT_FALSE(m.trackingFault());
}

// Verifies: SR-015
TEST(SpeedMonitor, OverspeedNeedsTwoHundredMilliseconds) {
  SafetyConfig cfg;
  SpeedMonitor m(cfg);
  m.update(kDt, 1.0, 1.0, 1.0, false);
  for (int i = 0; i < 9; ++i) m.update(kDt, 1.0, 1.2, 1.2, false);  // 180 ms over
  EXPECT_FALSE(m.overspeed());
  m.update(kDt, 1.0, 1.2, 1.2, false);  // 200 ms
  EXPECT_TRUE(m.overspeed());
  m.update(kDt, 1.0, 0.0, 0.0, false);
  EXPECT_TRUE(m.overspeed()) << "overspeed latches until reset";
  m.reset();
  EXPECT_FALSE(m.overspeed());
}

// Verifies: SR-015
TEST(SpeedMonitor, ShortSpikesAreFiltered) {
  SafetyConfig cfg;
  SpeedMonitor m(cfg);
  for (int i = 0; i < 50; ++i) m.update(kDt, 1.0, i % 5 == 0 ? 1.3 : 1.0, 1.0, false);
  EXPECT_FALSE(m.overspeed());
}

// Verifies: SR-015
TEST(SpeedMonitor, EnvelopeFallsAtProtectiveRate) {
  SafetyConfig cfg;
  SpeedMonitor m(cfg);
  m.update(kDt, 1.5, 1.5, 1.5, false);
  m.update(kDt, 0.0, 1.5, 1.5, false);
  EXPECT_NEAR(m.envelope(), 1.5 - cfg.protective_decel * kDt, 1e-12);
  for (int i = 0; i < 200; ++i) m.update(kDt, 0.0, 0.0, 0.0, false);
  EXPECT_DOUBLE_EQ(m.envelope(), 0.0);
}

// Verifies: SR-016
TEST(SpeedMonitor, FollowingErrorTripsAfterThreeHundredMilliseconds) {
  SafetyConfig cfg;
  SpeedMonitor m(cfg);
  for (int i = 0; i < 14; ++i) m.update(kDt, 1.5, 0.6, 1.0, false);  // 280 ms
  EXPECT_FALSE(m.trackingFault());
  m.update(kDt, 1.5, 0.6, 1.0, false);
  EXPECT_TRUE(m.trackingFault());
}

// Verifies: SR-016
TEST(SpeedMonitor, FollowingErrorIgnoredWhileBraking) {
  SafetyConfig cfg;
  SpeedMonitor m(cfg);
  for (int i = 0; i < 50; ++i) m.update(kDt, 0.0, 0.8, 0.0, true);
  EXPECT_FALSE(m.trackingFault());
}

// Regression: when wheel feedback stopped arriving, the last speed reading
// stayed at 1.5 m/s while the envelope fell, and a false OVERSPEED replaced
// the real DRIVE_FEEDBACK_LOST fault. Found in the drive_feedback_loss scenario.
TEST(SpeedMonitor, StaleFeedbackIsNotJudged) {
  SafetyConfig cfg;
  SpeedMonitor m(cfg);
  m.update(kDt, 1.5, 1.5, 1.5, false);
  for (int i = 0; i < 50; ++i) m.update(kDt, 0.0, 1.5, 0.0, false, /*feedback_valid=*/false);
  EXPECT_FALSE(m.overspeed());
  EXPECT_FALSE(m.trackingFault());
}
