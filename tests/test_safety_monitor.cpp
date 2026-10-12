#include <gtest/gtest.h>

#include "tugline/safety.h"

using namespace tug;

namespace {

// A 40 m straight aisle along y = 0 with a 0.5 m/s walkway from x = 20 to 24
// and a no-entry zone from x = 30 on.
const char* kAisle =
    "node A 0 0\nnode B 40 0\nedge A B\n"
    "zone WALK pedestrian 20 -5 24 5 0.5\n"
    "zone CLOSED noentry 30 -5 40 5\n";

class MonitorTest : public ::testing::Test {
 protected:
  MonitorTest() : map_(parseMap(kAisle)), mon_(cfg_, map_) {}

  SafetyInputs inputs(double t, double v, double x = 5.0) {
    SafetyInputs in;
    in.t = t;
    in.scan = &scan_;
    in.new_scan = true;
    in.scan_age = 0.0;
    in.heartbeat_age = 0.0;
    in.v_meas = v;
    in.v_cmd = v;
    in.pose = Pose{x, 0.0, 0.0};
    return in;
  }
  // Two calls so the two-scan confirmation sees the object.
  SafetyDecision evalTwice(SafetyInputs in) {
    mon_.evaluate(in);
    in.t += 0.04;
    return mon_.evaluate(in);
  }
  void objectAhead(double gap) {  // small cluster `gap` meters past the bumper
    const double x = cfg_.length / 2.0 + gap;
    scan_ = {{x, -0.02}, {x, 0.0}, {x, 0.02}};
  }

  VehicleConfig cfg_;
  MapData map_;
  SafetyMonitor mon_;
  std::vector<Vec2> scan_;
};

}  // namespace

TEST_F(MonitorTest, ClearAisleAllowsFullSpeed) {
  const SafetyDecision d = evalTwice(inputs(10.0, 1.5));
  EXPECT_EQ(d.stop, StopKind::None);
  EXPECT_DOUBLE_EQ(d.allowed_speed, 1.5);
  EXPECT_EQ(d.reasons, 0);
}

// Verifies: SR-001
TEST_F(MonitorTest, ObjectInCurrentProtectiveFieldStops) {
  objectAhead(1.0);  // inside the 1.5 m/s field, outside the 0.8 m/s field
  const SafetyDecision d = evalTwice(inputs(10.0, 1.4));
  EXPECT_EQ(d.stop, StopKind::Protective);
  EXPECT_TRUE(d.reasons & reason::kFieldProtective);
  EXPECT_DOUBLE_EQ(d.allowed_speed, 0.0);
  EXPECT_EQ(stopCategory(d.stop), 2);
}

// Verifies: SR-003
TEST_F(MonitorTest, SameObjectOnlyLimitsSpeedWhenSlow) {
  objectAhead(1.0);
  const SafetyDecision d = evalTwice(inputs(10.0, 0.5));
  EXPECT_EQ(d.stop, StopKind::None);
  EXPECT_LE(d.allowed_speed, 0.8);  // may not speed up into the band whose field is blocked
}

// Verifies: SR-004
TEST_F(MonitorTest, WarningFieldSlowsDown) {
  objectAhead(1.3);  // past the 0.8 m/s protective field, inside its warning field
  const SafetyDecision d = evalTwice(inputs(10.0, 0.7));
  EXPECT_EQ(d.stop, StopKind::None);
  EXPECT_TRUE(d.reasons & reason::kFieldWarning);
  EXPECT_DOUBLE_EQ(d.allowed_speed, cfg_.safety.slow_speed);
}

// Verifies: SR-005
TEST_F(MonitorTest, OneScanFlickerDoesNotStop) {
  objectAhead(0.2);
  std::vector<Vec2> clear;
  SafetyInputs in = inputs(10.0, 1.0);
  in.scan = &clear;
  mon_.evaluate(in);  // clear history
  in.t += 0.04;
  in.scan = &scan_;
  const SafetyDecision d = mon_.evaluate(in);  // object appears in one scan only
  EXPECT_FALSE(d.reasons & reason::kFieldProtective);
  EXPECT_EQ(d.stop, StopKind::None);
  in.t += 0.04;
  EXPECT_TRUE(mon_.evaluate(in).reasons & reason::kFieldProtective);  // second scan confirms it
}

// Verifies: SR-006
TEST_F(MonitorTest, ResumeOnlyAfterFieldClearForOneSecond) {
  objectAhead(0.2);
  EXPECT_EQ(evalTwice(inputs(10.0, 0.2)).stop, StopKind::Protective);
  scan_.clear();
  SafetyInputs in = inputs(10.1, 0.0);
  SafetyDecision d = mon_.evaluate(in);
  in.t = 10.12;
  d = mon_.evaluate(in);
  EXPECT_EQ(d.stop, StopKind::Protective);
  EXPECT_TRUE(d.reasons & reason::kResumeHold);
  in.t = 11.0;
  EXPECT_EQ(mon_.evaluate(in).stop, StopKind::Protective);
  in.t = 11.1;
  EXPECT_EQ(mon_.evaluate(in).stop, StopKind::None);
}

// Verifies: SR-007
TEST_F(MonitorTest, ZoneLimitAppliesInsideTheZone) {
  const SafetyDecision d = evalTwice(inputs(10.0, 0.4, 22.0));
  EXPECT_DOUBLE_EQ(d.allowed_speed, 0.5);
  EXPECT_TRUE(d.reasons & reason::kZoneLimit);
}

// Verifies: SR-007
TEST_F(MonitorTest, BrakingCurveReachesZoneLimitAtTheBoundary) {
  // Drive a point vehicle toward the walkway, always obeying the allowed speed
  // with a protective-rate deceleration and the full reaction time.
  double x = 10.0, v = 1.5, t = 0.0;
  const double dt = 0.02;
  const double front = cfg_.length / 2.0;
  double speed_at_entry = -1.0;
  std::vector<double> pending;  // commands delayed by the reaction time
  const int delay = static_cast<int>(cfg_.safety.reaction_time_s / dt);
  while (x + front < 24.0) {
    SafetyInputs in = inputs(t, v, x);
    const double allowed = mon_.evaluate(in).allowed_speed;
    pending.push_back(allowed);
    const double target = pending.size() > static_cast<std::size_t>(delay) ? pending[pending.size() - 1 - delay] : 1.5;
    v = target < v ? std::max(target, v - cfg_.safety.protective_decel * dt) : std::min(target, v + 0.5 * dt);
    x += v * dt;
    t += dt;
    if (speed_at_entry < 0.0 && x + front >= 20.0) speed_at_entry = v;
  }
  ASSERT_GE(speed_at_entry, 0.0);
  EXPECT_LE(speed_at_entry, 0.5 + 1e-6);
}

// Verifies: SR-008
TEST_F(MonitorTest, StopsBeforeNoEntryZone) {
  // Bumper 0.3 m from the closed zone.
  const SafetyDecision d = evalTwice(inputs(10.0, 0.0, 30.0 - cfg_.length / 2.0 - 0.3));
  EXPECT_EQ(d.stop, StopKind::Protective);
  EXPECT_TRUE(d.reasons & reason::kNoEntry);
  // Farther away it only limits speed.
  SafetyMonitor fresh(cfg_, map_);
  SafetyInputs far = inputs(10.0, 1.0, 30.0 - cfg_.length / 2.0 - 1.2);
  const SafetyDecision d2 = fresh.evaluate(far);
  EXPECT_EQ(d2.stop, StopKind::None);
  EXPECT_LT(d2.allowed_speed, 1.5);
}

// Verifies: SR-013
TEST_F(MonitorTest, StaleScanStops) {
  SafetyInputs in = inputs(10.0, 1.0);
  in.scan_age = 0.19;
  EXPECT_EQ(mon_.evaluate(in).stop, StopKind::None);
  in.t += 0.02;
  in.scan_age = 0.21;
  const SafetyDecision d = mon_.evaluate(in);
  EXPECT_EQ(d.stop, StopKind::Protective);
  EXPECT_TRUE(d.reasons & reason::kScanStale);
}

// Verifies: SR-014
TEST_F(MonitorTest, LostFleetHeartbeatStops) {
  SafetyInputs in = inputs(10.0, 1.0);
  in.heartbeat_age = 0.49;
  EXPECT_EQ(mon_.evaluate(in).stop, StopKind::None);
  in.heartbeat_age = 0.51;
  const SafetyDecision d = mon_.evaluate(in);
  EXPECT_EQ(d.stop, StopKind::Protective);
  EXPECT_TRUE(d.reasons & reason::kCommsLost);
}

// Verifies: SR-019
TEST_F(MonitorTest, RotationBlockedByObjectInSweptCircle) {
  const double r = cfg_.sweepRadius() + cfg_.safety.rotation_margin_m;
  scan_ = {{0.0, -(r - 0.05)}, {0.02, -(r - 0.05)}};
  SafetyInputs in = inputs(10.0, 0.0);
  in.rotating = true;
  SafetyDecision d = evalTwice(in);
  EXPECT_EQ(d.stop, StopKind::Protective);
  EXPECT_TRUE(d.reasons & reason::kRotationBlocked);
  scan_ = {{0.0, -(r + 0.05)}, {0.02, -(r + 0.05)}};
  in.t = 20.0;
  d = evalTwice(in);
  EXPECT_FALSE(d.reasons & reason::kRotationBlocked);
}

// Verifies: SR-019
// Regression for docs/rca/RCA-001: while turning in place, the forward field
// swept over a conveyor beside the station and held the vehicle forever.
TEST_F(MonitorTest, ForwardFieldDoesNotApplyWhileRotatingInPlace) {
  scan_ = {{0.85, 0.48}, {0.87, 0.48}};  // 0.98 m from center: outside the swept circle, inside the field
  SafetyInputs in = inputs(10.0, 0.0);
  in.rotating = true;
  const SafetyDecision d = evalTwice(in);
  EXPECT_FALSE(d.reasons & reason::kFieldProtective);
  EXPECT_EQ(d.stop, StopKind::None);
  in.rotating = false;
  in.t = 30.0;
  EXPECT_TRUE(evalTwice(in).reasons & reason::kFieldProtective);
}

TEST_F(MonitorTest, StopKindsFromHigherLevelInputs) {
  SafetyInputs in = inputs(10.0, 1.0);
  in.critical_fault = true;
  EXPECT_EQ(mon_.evaluate(in).stop, StopKind::FaultStop);
  in.estop_active = true;
  const SafetyDecision d = mon_.evaluate(in);
  EXPECT_EQ(d.stop, StopKind::Emergency);
  EXPECT_EQ(stopCategory(d.stop), 0);
  in.estop_active = false;
  in.critical_fault = false;
  in.overspeed = true;
  EXPECT_EQ(mon_.evaluate(in).stop, StopKind::Emergency);
}

TEST(SafetyReasons, Describe) {
  EXPECT_EQ(describeReasons(0), "-");
  EXPECT_EQ(describeReasons(reason::kEStop | reason::kZoneLimit), "ZONE_LIMIT|ESTOP");
}
