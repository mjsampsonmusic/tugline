#include "tugline/serial_link.h"

#include "tugline/can.h"

namespace tug {

uint16_t crc16Ccitt(const uint8_t* data, std::size_t len) {
  uint16_t crc = 0xFFFF;
  for (std::size_t i = 0; i < len; ++i) {
    crc = static_cast<uint16_t>(crc ^ (data[i] << 8));
    for (int b = 0; b < 8; ++b) {
      crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021) : static_cast<uint16_t>(crc << 1);
    }
  }
  return crc;
}

std::vector<uint8_t> cobsEncode(const std::vector<uint8_t>& in) {
  // Standard COBS: each block starts with a code byte giving the distance to
  // the next zero. A full block of 254 data bytes ends without a zero.
  std::vector<uint8_t> out;
  out.reserve(in.size() + in.size() / 254 + 2);
  std::size_t code_pos = 0;
  out.push_back(0);  // placeholder for the first code byte
  uint8_t code = 1;
  for (std::size_t i = 0; i < in.size(); ++i) {
    const uint8_t byte = in[i];
    if (byte != 0) {
      out.push_back(byte);
      ++code;
    }
    if (byte == 0 || code == 0xFF) {
      out[code_pos] = code;
      code = 1;
      code_pos = out.size();
      const bool more = i + 1 < in.size();
      if (byte == 0 || more) out.push_back(0);
      else return out;  // input ended exactly on a full block
    }
  }
  out[code_pos] = code;
  return out;
}

std::optional<std::vector<uint8_t>> cobsDecode(const std::vector<uint8_t>& in) {
  std::vector<uint8_t> out;
  out.reserve(in.size());
  std::size_t i = 0;
  while (i < in.size()) {
    const uint8_t code = in[i];
    if (code == 0 || i + code > in.size()) return std::nullopt;
    for (std::size_t k = 1; k < code; ++k) {
      if (in[i + k] == 0) return std::nullopt;
      out.push_back(in[i + k]);
    }
    i += code;
    if (code != 0xFF && i < in.size()) out.push_back(0);
  }
  return out;
}

std::vector<uint8_t> encodeScanFrame(const ScanFrame& scan) {
  std::vector<uint8_t> payload;
  payload.reserve(9 + scan.ranges_mm.size() * 2 + 2);
  uint8_t tmp[2];
  payload.push_back(kScanFrameType);
  putU16(tmp, scan.seq);
  payload.insert(payload.end(), tmp, tmp + 2);
  putI16(tmp, scan.angle_min_cdeg);
  payload.insert(payload.end(), tmp, tmp + 2);
  putU16(tmp, scan.angle_inc_cdeg);
  payload.insert(payload.end(), tmp, tmp + 2);
  putU16(tmp, static_cast<uint16_t>(scan.ranges_mm.size()));
  payload.insert(payload.end(), tmp, tmp + 2);
  for (uint16_t r : scan.ranges_mm) {
    putU16(tmp, r);
    payload.insert(payload.end(), tmp, tmp + 2);
  }
  putU16(tmp, crc16Ccitt(payload.data(), payload.size()));
  payload.insert(payload.end(), tmp, tmp + 2);
  std::vector<uint8_t> out = cobsEncode(payload);
  out.push_back(0x00);
  return out;
}

std::vector<ScanFrame> SerialFrameDecoder::feed(const uint8_t* data, std::size_t len) {
  std::vector<ScanFrame> scans;
  for (std::size_t i = 0; i < len; ++i) {
    const uint8_t byte = data[i];
    if (byte != 0x00) {
      if (buf_.size() >= kMaxSerialFrame) {
        overflow_ = true;  // keep discarding until the next delimiter
        continue;
      }
      buf_.push_back(byte);
      continue;
    }
    // Delimiter: try to decode what we collected.
    if (overflow_) {
      ++framing_errors_;
      overflow_ = false;
      buf_.clear();
      continue;
    }
    if (buf_.empty()) continue;  // back-to-back delimiters are allowed
    auto decoded = cobsDecode(buf_);
    buf_.clear();
    if (!decoded || decoded->size() < 11) {
      ++framing_errors_;
      continue;
    }
    const std::vector<uint8_t>& p = *decoded;
    const uint16_t crc = getU16(&p[p.size() - 2]);
    if (crc16Ccitt(p.data(), p.size() - 2) != crc) {
      ++crc_errors_;
      continue;
    }
    if (p[0] != kScanFrameType) {
      ++framing_errors_;
      continue;
    }
    ScanFrame scan;
    scan.seq = getU16(&p[1]);
    scan.angle_min_cdeg = getI16(&p[3]);
    scan.angle_inc_cdeg = getU16(&p[5]);
    const uint16_t n = getU16(&p[7]);
    if (p.size() != 9u + 2u * n + 2u) {
      ++framing_errors_;
      continue;
    }
    scan.ranges_mm.resize(n);
    for (uint16_t k = 0; k < n; ++k) scan.ranges_mm[k] = getU16(&p[9 + 2 * k]);
    ++good_;
    scans.push_back(std::move(scan));
  }
  return scans;
}

}  // namespace tug
