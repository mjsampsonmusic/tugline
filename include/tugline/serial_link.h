// serial_link.h - framing for the safety scanner's serial link.
//
// Each scan is packed into a payload, protected with CRC-16/CCITT-FALSE, then
// COBS encoded so the byte 0x00 only ever appears as a frame delimiter. The
// decoder accepts bytes in any chunk size, resynchronizes after garbage, and
// counts every frame it throws away.
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace tug {

uint16_t crc16Ccitt(const uint8_t* data, std::size_t len);

std::vector<uint8_t> cobsEncode(const std::vector<uint8_t>& in);
std::optional<std::vector<uint8_t>> cobsDecode(const std::vector<uint8_t>& in);

struct ScanFrame {
  uint16_t seq = 0;
  int16_t angle_min_cdeg = -18000;  // first beam angle, hundredths of a degree
  uint16_t angle_inc_cdeg = 50;     // spacing between beams
  std::vector<uint16_t> ranges_mm;  // 0 means no return
};

constexpr uint8_t kScanFrameType = 0x01;
constexpr std::size_t kMaxSerialFrame = 4096;

// Payload + CRC, COBS encoded, followed by the 0x00 delimiter.
std::vector<uint8_t> encodeScanFrame(const ScanFrame& scan);

class SerialFrameDecoder {
 public:
  // Feeds raw bytes. Returns every scan completed by these bytes.
  std::vector<ScanFrame> feed(const uint8_t* data, std::size_t len);
  std::vector<ScanFrame> feed(const std::vector<uint8_t>& bytes) { return feed(bytes.data(), bytes.size()); }

  uint32_t goodFrames() const { return good_; }
  uint32_t crcErrors() const { return crc_errors_; }
  uint32_t framingErrors() const { return framing_errors_; }

 private:
  std::vector<uint8_t> buf_;
  bool overflow_ = false;
  uint32_t good_ = 0;
  uint32_t crc_errors_ = 0;
  uint32_t framing_errors_ = 0;
};

}  // namespace tug
