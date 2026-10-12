#include <gtest/gtest.h>

#include "tugline/conveyor_handshake.h"

using namespace tug;
using Phase = ConveyorHandshake::Phase;

namespace {
PlcToAgv plc(PlcCmd c, uint8_t seq, uint8_t station = 1) { return PlcToAgv{station, c, seq}; }
}  // namespace

TEST(Handshake, LoadHappyPath) {
  ConveyorHandshake h;
  ASSERT_TRUE(h.start(1, TransferAction::Load, true, true, 0.0));
  auto m = h.update(0.0, false);
  ASSERT_TRUE(m);
  EXPECT_EQ(m->req, AgvReq::RequestLoad);
  const uint8_t seq = m->seq;
  EXPECT_FALSE(h.rollersOn());

  h.onPlcFrame(plc(PlcCmd::Ready, seq), 0.3);
  EXPECT_TRUE(h.rollersOn());
  m = h.update(0.3, false);
  ASSERT_TRUE(m);
  EXPECT_EQ(m->req, AgvReq::RollersRunning);

  h.onPlcFrame(plc(PlcCmd::ConveyorRunning, seq), 0.5);
  EXPECT_EQ(h.phase(), Phase::Transferring);
  EXPECT_FALSE(h.update(1.0, false));
  EXPECT_FALSE(h.update(2.5, true));  // sensor just changed: must settle first
  m = h.update(2.7, true);
  ASSERT_TRUE(m);
  EXPECT_EQ(m->req, AgvReq::TransferDone);
  EXPECT_FALSE(h.rollersOn());

  h.onPlcFrame(plc(PlcCmd::AckDone, seq), 2.9);
  EXPECT_EQ(h.phase(), Phase::Complete);
  EXPECT_FALSE(h.motionInhibited());
}

TEST(Handshake, UnloadWaitsForTheLoadToLeave) {
  ConveyorHandshake h;
  ASSERT_TRUE(h.start(2, TransferAction::Unload, true, true, 0.0));
  const uint8_t seq = h.update(0.0, true)->seq;
  h.onPlcFrame(plc(PlcCmd::Ready, seq, 2), 0.1);
  h.update(0.1, true);
  h.onPlcFrame(plc(PlcCmd::ConveyorRunning, seq, 2), 0.2);
  EXPECT_FALSE(h.update(1.0, true));
  EXPECT_FALSE(h.update(1.1, false));
  const auto m = h.update(1.3, false);
  ASSERT_TRUE(m);
  EXPECT_EQ(m->req, AgvReq::TransferDone);
}

// Verifies: SR-017
TEST(Handshake, RefusesToStartUnlessDockedAndStill) {
  ConveyorHandshake h;
  EXPECT_FALSE(h.start(1, TransferAction::Load, false, true, 0.0));
  EXPECT_FALSE(h.start(1, TransferAction::Load, true, false, 0.0));
  EXPECT_FALSE(h.start(1, TransferAction::None, true, true, 0.0));
  EXPECT_EQ(h.phase(), Phase::Idle);
  EXPECT_TRUE(h.start(1, TransferAction::Load, true, true, 0.0));
  EXPECT_FALSE(h.start(1, TransferAction::Load, true, true, 0.1)) << "no second transfer while one is running";
}

// Verifies: SR-017
TEST(Handshake, MotionInhibitedForTheWholeTransfer) {
  ConveyorHandshake h;
  EXPECT_FALSE(h.motionInhibited());
  h.start(1, TransferAction::Load, true, true, 0.0);
  const uint8_t seq = h.update(0.0, false)->seq;
  EXPECT_TRUE(h.motionInhibited());
  h.onPlcFrame(plc(PlcCmd::Ready, seq), 0.1);
  EXPECT_TRUE(h.motionInhibited());
  h.onPlcFrame(plc(PlcCmd::ConveyorRunning, seq), 0.2);
  EXPECT_TRUE(h.motionInhibited());
}

// Verifies: SR-018
TEST(Handshake, EveryStepTimesOutSafely) {
  struct Case {
    int steps;  // how many PLC answers arrive before it goes silent
    double fail_after;
  };
  const HandshakeTimeouts to;
  for (const Case c : {Case{0, to.ready_s}, Case{1, to.conveyor_s}, Case{2, to.transfer_s}, Case{3, to.ack_s}}) {
    ConveyorHandshake h(to);
    h.start(1, TransferAction::Load, true, true, 0.0);
    const uint8_t seq = h.update(0.0, false)->seq;
    double t = 0.0;
    bool load = false;
    if (c.steps >= 1) {
      h.onPlcFrame(plc(PlcCmd::Ready, seq), t += 0.1);
      h.update(t, load);
    }
    if (c.steps >= 2) h.onPlcFrame(plc(PlcCmd::ConveyorRunning, seq), t += 0.1);
    if (c.steps >= 3) {
      load = true;
      h.update(t += 0.1, load);
      ASSERT_TRUE(h.update(t += 0.3, load));  // TRANSFER_DONE
    }
    EXPECT_FALSE(h.update(t + c.fail_after - 0.05, load)) << "step " << c.steps;
    const auto m = h.update(t + c.fail_after + 0.05, load);
    ASSERT_TRUE(m) << "step " << c.steps;
    EXPECT_EQ(m->req, AgvReq::Abort);
    EXPECT_EQ(h.phase(), Phase::Failed);
    EXPECT_TRUE(h.timedOut());
    EXPECT_FALSE(h.rollersOn());
    EXPECT_FALSE(h.motionInhibited());
    EXPECT_FALSE(h.failure().empty());
  }
}

// Verifies: SR-018
TEST(Handshake, RefusalStopsRollers) {
  ConveyorHandshake h;
  h.start(1, TransferAction::Load, true, true, 0.0);
  const uint8_t seq = h.update(0.0, false)->seq;
  h.onPlcFrame(plc(PlcCmd::Ready, seq), 0.1);
  ASSERT_TRUE(h.rollersOn());
  h.onPlcFrame(plc(PlcCmd::Refused, seq), 0.2);
  EXPECT_FALSE(h.rollersOn());
  EXPECT_TRUE(h.refused());
  EXPECT_EQ(h.update(0.2, false)->req, AgvReq::Abort);
}

TEST(Handshake, IgnoresOtherStationsAndStaleSequenceNumbers) {
  ConveyorHandshake h;
  h.start(1, TransferAction::Load, true, true, 0.0);
  const uint8_t seq = h.update(0.0, false)->seq;
  h.onPlcFrame(plc(PlcCmd::Ready, seq, 2), 0.1);
  h.onPlcFrame(plc(PlcCmd::Ready, static_cast<uint8_t>(seq + 1)), 0.1);
  EXPECT_EQ(h.phase(), Phase::Requested);
  EXPECT_FALSE(h.rollersOn());
}

TEST(Handshake, AbortStopsRollersAndTellsThePlc) {
  ConveyorHandshake h;
  EXPECT_FALSE(h.abort(0.0, "nothing running"));
  h.start(1, TransferAction::Load, true, true, 0.0);
  const uint8_t seq = h.update(0.0, false)->seq;
  h.onPlcFrame(plc(PlcCmd::Ready, seq), 0.1);
  const auto m = h.abort(0.2, "e-stop");
  ASSERT_TRUE(m);
  EXPECT_EQ(m->req, AgvReq::Abort);
  EXPECT_FALSE(h.rollersOn());
  EXPECT_EQ(h.failure(), "e-stop");
  EXPECT_FALSE(h.timedOut());
}
