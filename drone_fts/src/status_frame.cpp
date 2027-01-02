#include "drone_fts/status_frame.hpp"

#include "drone_fts/crc.hpp"

namespace drone_fts
{

namespace
{
constexpr uint8_t kHeader0 = 0xF7;
constexpr uint8_t kHeader1 = 0x5A;
constexpr std::size_t kCrcAt = kStatusFrameBytes - 2;

constexpr unsigned kTestDone = 1, kLinkOk = 2, kGnssOk = 4, kBatteryOk = 8, kVolumeOk = 16, kArmed = 32;

uint8_t byte_of(uint32_t v, unsigned index)
{
  return static_cast<uint8_t>((v >> (8 * index)) & 0xFFU);
}

uint16_t frame_crc(const uint8_t * frame)
{
  return crc16_ccitt(frame + 2, kCrcAt - 2);
}
}  // namespace

void encode_status(const FtsStatus & s, uint8_t (& out)[kStatusFrameBytes])
{
  unsigned flags = 0;
  flags |= s.test_done ? kTestDone : 0U;
  flags |= s.link_ok ? kLinkOk : 0U;
  flags |= s.gnss_ok ? kGnssOk : 0U;
  flags |= s.battery_ok ? kBatteryOk : 0U;
  flags |= s.volume_ok ? kVolumeOk : 0U;
  flags |= s.armed ? kArmed : 0U;
  out[0] = kHeader0;
  out[1] = kHeader1;
  out[2] = kStatusFrameVersion;
  out[3] = static_cast<uint8_t>(s.state);
  out[4] = static_cast<uint8_t>(s.cause);
  out[5] = s.fix_type;
  out[6] = s.satellites;
  out[7] = s.inside ? 1 : 0;
  out[8] = byte_of(s.battery_mv, 0);
  out[9] = byte_of(s.battery_mv, 1);
  out[10] = s.link_quality;
  out[11] = static_cast<uint8_t>(flags);
  for (unsigned i = 0; i < 4; ++i) {
    out[12 + i] = byte_of(s.volume_hash, i);
  }
  const uint16_t crc = frame_crc(out);
  out[kCrcAt] = byte_of(crc, 0);
  out[kCrcAt + 1] = byte_of(crc, 1);
}

bool StatusFrameParser::push(uint8_t byte)
{
  buf_[len_++] = byte;
  if (len_ == kStatusFrameBytes) {
    // La cabecera ya está comprobada: el bucle del final solo conserva lo que empieza por ella
    const unsigned crc = static_cast<unsigned>(buf_[kCrcAt]) | (static_cast<unsigned>(buf_[kCrcAt + 1]) << 8);
    if (crc == frame_crc(buf_) && buf_[2] == kStatusFrameVersion && buf_[3] <= 3 && buf_[4] <= 2) {
      const uint8_t flags = buf_[11];
      status_.state = static_cast<FtsState>(buf_[3]);
      status_.cause = static_cast<Cause>(buf_[4]);
      status_.fix_type = buf_[5];
      status_.satellites = buf_[6];
      status_.inside = buf_[7] != 0;
      status_.battery_mv = static_cast<uint16_t>(buf_[8] | (buf_[9] << 8));
      status_.link_quality = buf_[10];
      status_.test_done = (flags & kTestDone) != 0;
      status_.link_ok = (flags & kLinkOk) != 0;
      status_.gnss_ok = (flags & kGnssOk) != 0;
      status_.battery_ok = (flags & kBatteryOk) != 0;
      status_.volume_ok = (flags & kVolumeOk) != 0;
      status_.armed = (flags & kArmed) != 0;
      status_.volume_hash = 0;
      for (unsigned i = 0; i < 4; ++i) {
        status_.volume_hash |= static_cast<uint32_t>(buf_[12 + i]) << (8 * i);
      }
      len_ = 0;
      return true;
    }
  }
  // Descarta bytes hasta que lo que queda pueda ser el principio de una trama
  while (len_ > 0 && (len_ == kStatusFrameBytes || buf_[0] != kHeader0 || (len_ > 1 && buf_[1] != kHeader1))) {
    --len_;
    for (std::size_t i = 0; i < len_; ++i) {
      buf_[i] = buf_[i + 1];
    }
  }
  return false;
}

}  // namespace drone_fts
