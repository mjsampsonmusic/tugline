#include <gtest/gtest.h>

#include <cmath>
#include <cstring>

#include "tugline/can.h"
#include "tugline/candump.h"

using namespace tug;

TEST(Can, Crc8J1850CheckValue) {
  const char* s = "123456789";
  EXPECT_EQ(crc8J1850(reinterpret_cast<const uint8_t*>(s), std::strlen(s)), 0x4B);
}

TEST(Can, SaturatingConversion) {
  EXPECT_EQ(toI16(40000.0), 32767);
  EXPECT_EQ(toI16(-40000.0), -32768);
  EXPECT_EQ(toI16(12.6), 13);
  EXPECT_EQ(toI16(std::nan("")), 0);
}

// Verifies: SR-022
TEST(Can, DriveCommandRoundTripAndCrc) {
  DriveCommand c;
  c.left_mmps = -1234;
  c.right_mmps = 1500;
  c.enable = true;
  c.brake = false;
  c.counter = 77;
  const CanFrame f = c.encode();
  EXPECT_EQ(f.id, canid::kDriveCommand);
  EXPECT_EQ(f.dlc, 8);
  const auto d = DriveCommand::decode(f);
  ASSERT_TRUE(d);
  EXPECT_EQ(d->left_mmps, -1234);
  EXPECT_EQ(d->right_mmps, 1500);
  EXPECT_TRUE(d->enable);
  EXPECT_FALSE(d->brake);
  EXPECT_EQ(d->counter, 77);
}

// Verifies: SR-022
TEST(Can, DriveCommandRejectsAnySingleBitError) {
  const CanFrame good = DriveCommand{300, 300, true, false, 5}.encode();
  for (int byte = 0; byte < 8; ++byte) {
    for (int bit = 0; bit < 8; ++bit) {
      CanFrame bad = good;
      bad.data[static_cast<std::size_t>(byte)] ^= static_cast<uint8_t>(1u << bit);
      EXPECT_FALSE(DriveCommand::decode(bad)) << "byte " << byte << " bit " << bit;
    }
  }
}

TEST(Can, DecodeRejectsWrongIdOrLength) {
  CanFrame f = WheelFeedback{1, 2, 3, 4}.encode();
  f.dlc = 7;
  EXPECT_FALSE(WheelFeedback::decode(f));
  f = WheelFeedback{1, 2, 3, 4}.encode();
  f.id = 0x181;
  EXPECT_FALSE(WheelFeedback::decode(f));
  EXPECT_FALSE(DriveCommand::decode(EStopStatus{}.encode()));
}

TEST(Can, AllMessagesRoundTrip) {
  {
    const auto m = EStopStatus::decode(EStopStatus{true, false, true, 9}.encode());
    ASSERT_TRUE(m);
    EXPECT_TRUE(m->ch1_closed);
    EXPECT_FALSE(m->ch2_closed);
    EXPECT_TRUE(m->reset_pressed);
    EXPECT_EQ(m->counter, 9);
  }
  {
    const auto m = WheelFeedback::decode(WheelFeedback{-5, 120, -800, 1500}.encode());
    ASSERT_TRUE(m);
    EXPECT_EQ(m->left_ticks, -5);
    EXPECT_EQ(m->right_ticks, 120);
    EXPECT_EQ(m->left_mmps, -800);
    EXPECT_EQ(m->right_mmps, 1500);
  }
  {
    const auto m = ImuData::decode(ImuData{-321, 4}.encode());
    ASSERT_TRUE(m);
    EXPECT_EQ(m->yaw_rate_mrad_s, -321);
  }
  {
    const auto m = SafetyStateMsg::decode(SafetyStateMsg{3, 2, 0x0421, 1, 800}.encode());
    ASSERT_TRUE(m);
    EXPECT_EQ(m->reasons, 0x0421);
    EXPECT_EQ(m->allowed_mmps, 800);
  }
  {
    const auto m = PlcToAgv::decode(PlcToAgv{2, PlcCmd::ConveyorRunning, 7}.encode());
    ASSERT_TRUE(m);
    EXPECT_EQ(m->cmd, PlcCmd::ConveyorRunning);
    EXPECT_EQ(m->seq, 7);
  }
  {
    const auto m = AgvToPlc::decode(AgvToPlc{1, AgvReq::TransferDone, 3}.encode());
    ASSERT_TRUE(m);
    EXPECT_EQ(m->req, AgvReq::TransferDone);
  }
  {
    const auto m = VehicleStatusMsg::decode(VehicleStatusMsg{2, -150, 1300, -3141, 200}.encode());
    ASSERT_TRUE(m);
    EXPECT_EQ(m->x_cm, -150);
    EXPECT_EQ(m->heading_mrad, -3141);
    EXPECT_EQ(m->jobs_finished, 200);
  }
  {
    const auto m = FleetCommand::decode(FleetCommand{FleetCmd::Dispatch, 2, TransferAction::Unload}.encode());
    ASSERT_TRUE(m);
    EXPECT_EQ(m->station, 2);
    EXPECT_EQ(m->action, TransferAction::Unload);
  }
  {
    const auto m = Heartbeat::decode(Heartbeat{canid::kVehicleHeartbeat, 250}.encode());
    ASSERT_TRUE(m);
    EXPECT_EQ(m->id, canid::kVehicleHeartbeat);
    EXPECT_EQ(m->counter, 250);
  }
  {
    const auto m = DiagFrame::decode(DiagFrame{0x0401, 3, true, 12}.encode());
    ASSERT_TRUE(m);
    EXPECT_EQ(m->code, 0x0401);
    EXPECT_TRUE(m->active);
    EXPECT_EQ(m->count, 12);
  }
}

TEST(Can, RejectsOutOfRangeEnumValues) {
  CanFrame f = PlcToAgv{1, PlcCmd::Ready, 1}.encode();
  f.data[1] = 9;
  EXPECT_FALSE(PlcToAgv::decode(f));
  f = FleetCommand{FleetCmd::Reset, 0, TransferAction::None}.encode();
  f.data[2] = 7;
  EXPECT_FALSE(FleetCommand::decode(f));
}

TEST(Candump, FormatMatchesCandumpLogStyle) {
  const CanFrame f = Heartbeat{canid::kFleetHeartbeat, 0x2A}.encode();
  EXPECT_EQ(formatCandump(12.34, f), "(0012.340000) can0 700#2A");
}

TEST(Candump, ParseRoundTrip) {
  const CanFrame f = DriveCommand{-10, 20, true, false, 3}.encode();
  const auto p = parseCandump(formatCandump(1.5, f, "vcan0"));
  ASSERT_TRUE(p);
  EXPECT_DOUBLE_EQ(p->time, 1.5);
  EXPECT_EQ(p->channel, "vcan0");
  EXPECT_EQ(p->frame, f);
}

TEST(Candump, ParseAcceptsLowercaseAndEmptyPayload) {
  const auto p = parseCandump("(1436509052.249713) vcan0 7e0#");
  ASSERT_TRUE(p);
  EXPECT_EQ(p->frame.id, 0x7E0);
  EXPECT_EQ(p->frame.dlc, 0);
}

TEST(Candump, ParseRejectsBadLines) {
  EXPECT_FALSE(parseCandump(""));
  EXPECT_FALSE(parseCandump("(1.0) can0 100"));              // no '#'
  EXPECT_FALSE(parseCandump("(1.0) can0 100#ABC"));          // odd hex length
  EXPECT_FALSE(parseCandump("(1.0) can0 800#00"));           // id over 11 bits
  EXPECT_FALSE(parseCandump("1.0 can0 100#00"));             // no parentheses
  EXPECT_FALSE(parseCandump("(x1.0) can0 100#00"));          // bad time
  EXPECT_FALSE(parseCandump("(1.0) can0 100#00112233445566778899"));  // more than 8 bytes
  EXPECT_FALSE(parseCandump("(1.0) can0 1G0#00"));           // bad id digit
}

TEST(Candump, DescribeNamesTheMessage) {
  EXPECT_NE(describeFrame(PlcToAgv{1, PlcCmd::Ready, 2}.encode()).find("READY"), std::string::npos);
  EXPECT_NE(describeFrame(DiagFrame{0x0201, 2, true, 1}.encode()).find("0x0201"), std::string::npos);
  CanFrame bad = DriveCommand{}.encode();
  bad.data[0] ^= 1;
  EXPECT_NE(describeFrame(bad).find("CRC ERROR"), std::string::npos);
  CanFrame unknown;
  unknown.id = 0x123;
  EXPECT_NE(describeFrame(unknown).find("UNKNOWN"), std::string::npos);
}
