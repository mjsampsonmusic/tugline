#include <gtest/gtest.h>

#include <cstring>
#include <random>

#include "tugline/serial_link.h"

using namespace tug;
using Bytes = std::vector<uint8_t>;

TEST(SerialLink, Crc16CcittCheckValue) {
  const char* s = "123456789";
  EXPECT_EQ(crc16Ccitt(reinterpret_cast<const uint8_t*>(s), std::strlen(s)), 0x29B1);
}

TEST(SerialLink, CobsKnownVectors) {
  EXPECT_EQ(cobsEncode({}), (Bytes{0x01}));
  EXPECT_EQ(cobsEncode({0x00}), (Bytes{0x01, 0x01}));
  EXPECT_EQ(cobsEncode({0x00, 0x00}), (Bytes{0x01, 0x01, 0x01}));
  EXPECT_EQ(cobsEncode({0x11, 0x22, 0x00, 0x33}), (Bytes{0x03, 0x11, 0x22, 0x02, 0x33}));
  EXPECT_EQ(cobsEncode({0x11, 0x22, 0x33, 0x44}), (Bytes{0x05, 0x11, 0x22, 0x33, 0x44}));
  EXPECT_EQ(cobsEncode({0x11, 0x00, 0x00, 0x00}), (Bytes{0x02, 0x11, 0x01, 0x01, 0x01}));
}

TEST(SerialLink, CobsFullBlockHasNoTrailingCode) {
  Bytes in;
  for (int i = 1; i <= 254; ++i) in.push_back(static_cast<uint8_t>(i));
  const Bytes out = cobsEncode(in);
  ASSERT_EQ(out.size(), 255u);
  EXPECT_EQ(out.front(), 0xFF);
  EXPECT_EQ(out.back(), 0xFE);
}

TEST(SerialLink, CobsRoundTripRandom) {
  std::mt19937 gen(42);
  for (int iter = 0; iter < 300; ++iter) {
    Bytes in(gen() % 700);
    for (auto& b : in) b = (gen() % 4 == 0) ? 0 : static_cast<uint8_t>(gen());
    const Bytes enc = cobsEncode(in);
    for (uint8_t b : enc) ASSERT_NE(b, 0) << "encoded data must never contain the delimiter";
    const auto dec = cobsDecode(enc);
    ASSERT_TRUE(dec);
    EXPECT_EQ(*dec, in);
  }
}

TEST(SerialLink, CobsDecodeRejectsMalformed) {
  EXPECT_FALSE(cobsDecode({0x00}));              // zero code
  EXPECT_FALSE(cobsDecode({0x05, 0x11, 0x22}));  // block runs past the end
  EXPECT_FALSE(cobsDecode({0x03, 0x11, 0x00}));  // zero inside a block
}

namespace {
ScanFrame sampleScan(uint16_t seq) {
  ScanFrame s;
  s.seq = seq;
  for (int i = 0; i < 720; ++i) s.ranges_mm.push_back(static_cast<uint16_t>(i % 5 == 0 ? 0 : 500 + i));
  return s;
}
}  // namespace

TEST(SerialLink, ScanFrameRoundTrip) {
  SerialFrameDecoder dec;
  const auto scans = dec.feed(encodeScanFrame(sampleScan(17)));
  ASSERT_EQ(scans.size(), 1u);
  EXPECT_EQ(scans[0].seq, 17);
  EXPECT_EQ(scans[0].angle_min_cdeg, -18000);
  EXPECT_EQ(scans[0].angle_inc_cdeg, 50);
  EXPECT_EQ(scans[0].ranges_mm, sampleScan(17).ranges_mm);
  EXPECT_EQ(dec.goodFrames(), 1u);
}

TEST(SerialLink, DecoderAcceptsOneByteAtATime) {
  SerialFrameDecoder dec;
  const Bytes bytes = encodeScanFrame(sampleScan(3));
  std::vector<ScanFrame> all;
  for (uint8_t b : bytes) {
    auto got = dec.feed(&b, 1);
    all.insert(all.end(), got.begin(), got.end());
  }
  ASSERT_EQ(all.size(), 1u);
  EXPECT_EQ(all[0].seq, 3);
}

TEST(SerialLink, CorruptFrameIsCountedAndNextFrameDecodes) {
  SerialFrameDecoder dec;
  Bytes bad = encodeScanFrame(sampleScan(1));
  bad[bad.size() / 2] ^= 0x5A;
  if (bad[bad.size() / 2] == 0) bad[bad.size() / 2] = 0x01;
  Bytes stream = bad;
  const Bytes good = encodeScanFrame(sampleScan(2));
  stream.insert(stream.end(), good.begin(), good.end());
  const auto scans = dec.feed(stream);
  ASSERT_EQ(scans.size(), 1u);
  EXPECT_EQ(scans[0].seq, 2);
  EXPECT_EQ(dec.crcErrors() + dec.framingErrors(), 1u);
}

TEST(SerialLink, ResynchronizesAfterGarbage) {
  SerialFrameDecoder dec;
  Bytes stream{0x13, 0x37, 0xFF, 0x00};  // line noise, then a delimiter
  const Bytes good = encodeScanFrame(sampleScan(9));
  stream.insert(stream.end(), good.begin(), good.end());
  const auto scans = dec.feed(stream);
  ASSERT_EQ(scans.size(), 1u);
  EXPECT_EQ(dec.framingErrors(), 1u);
}

TEST(SerialLink, OverlongFrameIsDiscarded) {
  SerialFrameDecoder dec;
  Bytes stream(kMaxSerialFrame + 500, 0x42);
  stream.push_back(0x00);
  const Bytes good = encodeScanFrame(sampleScan(4));
  stream.insert(stream.end(), good.begin(), good.end());
  const auto scans = dec.feed(stream);
  ASSERT_EQ(scans.size(), 1u);
  EXPECT_EQ(scans[0].seq, 4);
  EXPECT_EQ(dec.framingErrors(), 1u);
}

TEST(SerialLink, BackToBackDelimitersAreHarmless) {
  SerialFrameDecoder dec;
  Bytes stream{0x00, 0x00, 0x00};
  const Bytes good = encodeScanFrame(sampleScan(5));
  stream.insert(stream.end(), good.begin(), good.end());
  EXPECT_EQ(dec.feed(stream).size(), 1u);
  EXPECT_EQ(dec.framingErrors(), 0u);
}

TEST(SerialLink, LengthFieldMismatchIsRejected) {
  // Valid CRC over a payload whose declared beam count is wrong.
  Bytes payload{kScanFrameType, 1, 0, 0x50, 0xB9, 50, 0, 5, 0, 0xE8, 0x03};
  const uint16_t crc = crc16Ccitt(payload.data(), payload.size());
  payload.push_back(static_cast<uint8_t>(crc & 0xFF));
  payload.push_back(static_cast<uint8_t>(crc >> 8));
  Bytes frame = cobsEncode(payload);
  frame.push_back(0);
  SerialFrameDecoder dec;
  EXPECT_TRUE(dec.feed(frame).empty());
  EXPECT_EQ(dec.framingErrors(), 1u);
}
