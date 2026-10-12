// Integration tests: the real Controller driven with hand-built CAN frames and
// scanner bytes, the way a hardware-in-the-loop bench would drive it.
#include <gtest/gtest.h>

#include "plant.h"
#include "tugline/controller.h"

using namespace tug;

namespace {

const char* kMap =
    "bounds -5 -5 20 5\n"
    "node A 0 0\nnode B 10 0\nedge A B\n"
    "station 1 B none\n"
    "station 2 B conveyor\n";

struct BenchInputs {
  bool scan = true;
  bool wheel = true;
  bool imu = true;
  bool heartbeat = true;
  bool estop_ch1 = true;
  bool estop_ch2 = true;
  bool estop_reset = false;
  std::vector<CanFrame> extra;
};

class Bench {
 public:
  Bench() : ctl_(VehicleConfig{}, parseMap(kMap)) { ctl_.setInitialPose(Pose{0, 0, 0}); }

  ControllerOutputs cycle(const BenchInputs& b = {}) {
    ControllerInputs in;
    in.frames = b.extra;
    in.frames.push_back(EStopStatus{b.estop_ch1, b.estop_ch2, b.estop_reset, ctr_}.encode());
    if (b.wheel) in.frames.push_back(WheelFeedback{}.encode());
    if (b.imu) in.frames.push_back(ImuData{0, ctr_}.encode());
    if (b.heartbeat) in.frames.push_back(Heartbeat{canid::kFleetHeartbeat, ctr_}.encode());
    if (b.scan && n_ % 2 == 0) {
      ScanFrame s;
      s.seq = ctr_;
      s.ranges_mm.assign(720, 0);  // empty warehouse: no returns
      in.serial = encodeScanFrame(s);
    }
    ++ctr_;
    const ControllerOutputs out = ctl_.step(t(), in);
    ++n_;
    return out;
  }
  ControllerOutputs run(int cycles, const BenchInputs& b = {}) {
    ControllerOutputs last;
    for (int i = 0; i < cycles; ++i) last = cycle(b);
    return last;
  }
  double t() const { return n_ * 0.02; }
  Controller& ctl() { return ctl_; }

 private:
  Controller ctl_;
  int n_ = 0;
  uint8_t ctr_ = 0;
};

std::optional<DriveCommand> driveOf(const ControllerOutputs& out) {
  for (const CanFrame& f : out.frames)
    if (f.id == canid::kDriveCommand) return DriveCommand::decode(f);
  return std::nullopt;
}

std::optional<SafetyStateMsg> safetyOf(const ControllerOutputs& out) {
  for (const CanFrame& f : out.frames)
    if (f.id == canid::kSafetyState) return SafetyStateMsg::decode(f);
  return std::nullopt;
}

int countId(const ControllerOutputs& out, uint16_t id) {
  int n = 0;
  for (const CanFrame& f : out.frames) n += f.id == id;
  return n;
}

CanFrame dispatch(uint8_t station, TransferAction a = TransferAction::None) {
  return FleetCommand{FleetCmd::Dispatch, station, a}.encode();
}

}  // namespace

// Verifies: SR-020
TEST(Controller, BootsAsSoonAsEveryInputReports) {
  Bench b;
  b.cycle();
  EXPECT_EQ(b.ctl().state(), VehicleState::Idle);
  EXPECT_FALSE(b.ctl().diagnostics().active(fault::kSelfTestFailed));
}

// Verifies: SR-020
TEST(Controller, SelfTestFailsWithoutScannerAndNeverDrives) {
  Bench b;
  BenchInputs no_scan;
  no_scan.scan = false;
  for (int i = 0; i < 110; ++i) {
    const auto drive = driveOf(b.cycle(no_scan));
    ASSERT_TRUE(drive);
    EXPECT_FALSE(drive->enable);
    EXPECT_TRUE(drive->brake);
  }
  EXPECT_EQ(b.ctl().state(), VehicleState::Fault);
  EXPECT_TRUE(b.ctl().diagnostics().active(fault::kSelfTestFailed));
  // A dispatch is ignored while faulted.
  BenchInputs cmd = no_scan;
  cmd.extra = {dispatch(1)};
  b.cycle(cmd);
  EXPECT_EQ(b.ctl().state(), VehicleState::Fault);
}

// Verifies: SR-009
TEST(Controller, EStopBrakesInTheSameCycle) {
  Bench b;
  b.cycle();
  BenchInputs go;
  go.extra = {dispatch(1)};
  b.cycle(go);
  ASSERT_EQ(b.ctl().state(), VehicleState::Auto);
  b.run(20);
  const auto before = driveOf(b.cycle());
  ASSERT_TRUE(before);
  EXPECT_TRUE(before->enable);

  BenchInputs pressed;
  pressed.estop_ch1 = pressed.estop_ch2 = false;
  const ControllerOutputs out = b.cycle(pressed);
  const auto drive = driveOf(out);
  ASSERT_TRUE(drive);
  EXPECT_FALSE(drive->enable);
  EXPECT_TRUE(drive->brake);
  EXPECT_EQ(drive->left_mmps, 0);
  EXPECT_EQ(drive->right_mmps, 0);
  ASSERT_TRUE(safetyOf(out));
  EXPECT_EQ(safetyOf(out)->stop_category, 0);
  EXPECT_EQ(b.ctl().state(), VehicleState::EStop);
}

// Verifies: SR-010
TEST(Controller, EStopNeedsResetThenFleetResume) {
  Bench b;
  b.cycle();
  BenchInputs go;
  go.extra = {dispatch(1)};
  b.cycle(go);
  BenchInputs pressed;
  pressed.estop_ch1 = pressed.estop_ch2 = false;
  b.run(5, pressed);
  b.run(10);  // released, no reset
  EXPECT_EQ(b.ctl().state(), VehicleState::EStop);
  BenchInputs reset;
  reset.estop_reset = true;
  b.cycle(reset);
  b.cycle();
  EXPECT_EQ(b.ctl().state(), VehicleState::Idle) << "reset leaves the vehicle idle, not driving";
  EXPECT_EQ(b.ctl().jobPhase(), JobPhase::Drive) << "the job is kept for the fleet to resume";
  BenchInputs resume;
  resume.extra = {FleetCommand{FleetCmd::Resume, 0, TransferAction::None}.encode()};
  b.cycle(resume);
  EXPECT_EQ(b.ctl().state(), VehicleState::Auto);
}

// Verifies: SR-022
TEST(Controller, EveryDriveCommandHasTheNextCounterAndAValidCrc) {
  Bench b;
  int last = -1;
  for (int i = 0; i < 300; ++i) {
    const ControllerOutputs out = b.cycle();
    ASSERT_EQ(countId(out, canid::kDriveCommand), 1);
    const auto d = driveOf(out);
    ASSERT_TRUE(d) << "CRC must be valid";
    if (last >= 0) {
      EXPECT_EQ(d->counter, static_cast<uint8_t>(last + 1));
    }
    last = d->counter;
  }
}

// Verifies: SR-021
TEST(Controller, LostWheelFeedbackIsAFaultUntilResetWithFeedbackBack) {
  Bench b;
  b.run(5);
  BenchInputs no_wheel;
  no_wheel.wheel = false;
  b.run(4, no_wheel);  // 80 ms: inside the timeout
  EXPECT_EQ(b.ctl().state(), VehicleState::Idle);
  b.run(3, no_wheel);  // past 100 ms
  EXPECT_EQ(b.ctl().state(), VehicleState::Fault);
  EXPECT_TRUE(b.ctl().diagnostics().active(fault::kDriveFeedbackLost));

  BenchInputs reset_without = no_wheel;
  reset_without.extra = {FleetCommand{FleetCmd::Reset, 0, TransferAction::None}.encode()};
  b.cycle(reset_without);
  EXPECT_EQ(b.ctl().state(), VehicleState::Fault) << "reset must be refused while feedback is still missing";

  b.run(3);  // feedback back
  BenchInputs reset;
  reset.extra = {FleetCommand{FleetCmd::Reset, 0, TransferAction::None}.encode()};
  b.cycle(reset);
  EXPECT_EQ(b.ctl().state(), VehicleState::Idle);
}

TEST(Controller, DispatchStartsAJobAndStatusIsReportedAtTenHertz) {
  Bench b;
  b.cycle();
  BenchInputs go;
  go.extra = {dispatch(1)};
  b.cycle(go);
  EXPECT_EQ(b.ctl().state(), VehicleState::Auto);
  EXPECT_EQ(b.ctl().jobPhase(), JobPhase::Drive);
  int status = 0, heartbeats = 0;
  for (int i = 0; i < 50; ++i) {  // one second
    const ControllerOutputs out = b.cycle();
    status += countId(out, canid::kVehicleStatus);
    heartbeats += countId(out, canid::kVehicleHeartbeat);
  }
  EXPECT_EQ(status, 10);
  EXPECT_EQ(heartbeats, 10);
}

TEST(Controller, UnknownStationIsRejectedWithAFault) {
  Bench b;
  b.cycle();
  BenchInputs go;
  go.extra = {dispatch(99)};
  const ControllerOutputs out = b.cycle(go);
  EXPECT_EQ(b.ctl().state(), VehicleState::Idle);
  EXPECT_TRUE(b.ctl().diagnostics().active(fault::kRouteNotFound));
  EXPECT_EQ(b.ctl().jobsFailed(), 1);
  EXPECT_GE(countId(out, canid::kDiagnostic), 1);
}

TEST(Controller, LostGyroDegradesWithoutStopping) {
  Bench b;
  b.cycle();
  BenchInputs no_imu;
  no_imu.imu = false;
  b.run(10, no_imu);
  EXPECT_TRUE(b.ctl().diagnostics().active(fault::kImuLost));
  EXPECT_EQ(b.ctl().state(), VehicleState::Idle);
  b.run(2);
  EXPECT_FALSE(b.ctl().diagnostics().active(fault::kImuLost));
}

TEST(Controller, EventLogRecordsTransitions) {
  Bench b;
  b.cycle();
  const auto events = b.ctl().takeEvents();
  ASSERT_FALSE(events.empty());
  EXPECT_NE(events[0].find("BOOT -> IDLE"), std::string::npos);
  EXPECT_TRUE(b.ctl().takeEvents().empty());
}

// The simulated drive behaves like a real one toward bad commands.
// Verifies: SR-022
TEST(SimulatedDrive, RejectsRepeatedCountersAndBadCrc) {
  sim::Plant p(sim::PlantConfig{}, Pose{});
  const CanFrame f = DriveCommand{500, 500, true, false, 10}.encode();
  EXPECT_TRUE(p.receive(f, 0.0));
  EXPECT_FALSE(p.receive(f, 0.02)) << "a repeated counter means a stuck sender";
  CanFrame bad = DriveCommand{500, 500, true, false, 11}.encode();
  bad.data[1] ^= 0x10;
  EXPECT_FALSE(p.receive(bad, 0.04));
  EXPECT_EQ(p.rejectedFrames(), 2u);
}

TEST(SimulatedDrive, WatchdogBrakesWhenCommandsStop) {
  sim::Plant p(sim::PlantConfig{}, Pose{});
  for (int i = 0; i < 100; ++i) {
    p.receive(DriveCommand{1000, 1000, true, false, static_cast<uint8_t>(i)}.encode(), i * 0.02);
    p.step(0.02, i * 0.02);
  }
  EXPECT_NEAR(p.speed(), 1.0, 0.01);
  for (int i = 100; i < 200; ++i) p.step(0.02, i * 0.02);  // controller went silent
  EXPECT_TRUE(p.braking());
  EXPECT_DOUBLE_EQ(p.speed(), 0.0);
}
