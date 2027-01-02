#include "drone_fts/crsf.hpp"

#include "drone_fts/crc.hpp"

namespace drone_fts
{

namespace
{
constexpr uint16_t kLowMax = 500;
constexpr uint16_t kHighMin = 1500;
constexpr uint16_t kValidMin = 100;       // fuera de [100, 1900] el valor no lo ha puesto un interruptor
constexpr uint16_t kValidMax = 1900;
constexpr std::size_t kChannelsPayload = 22;
constexpr std::size_t kLinkPayload = 10;
}  // namespace

Switch switch_position(uint16_t value)
{
  if (value >= kValidMin && value <= kLowMax) {
    return Switch::LOW;
  }
  if (value >= kHighMin && value <= kValidMax) {
    return Switch::HIGH;
  }
  return Switch::MID;
}

CrsfParser::Event CrsfParser::push(uint8_t byte)
{
  buf_[len_++] = byte;
  while (len_ > 0) {
    const bool header_ok = buf_[0] == kSync && (len_ < 2 || (buf_[1] >= 2 && buf_[1] <= kMaxFrame - 2));
    if (header_ok) {
      const std::size_t frame = len_ < 2 ? kMaxFrame : static_cast<std::size_t>(buf_[1]) + 2;
      if (len_ < frame) {
        return Event::NONE;
      }
      if (crc8_dvb_s2(buf_ + 2, frame - 3) == buf_[frame - 1]) {
        const Event e = decode(frame - 4);
        discard(frame);
        return e;
      }
    }
    discard(1);   // no era el principio de una trama: se busca el siguiente dentro de lo ya recibido
  }
  return Event::NONE;
}

void CrsfParser::discard(std::size_t count)
{
  len_ -= count;
  for (std::size_t i = 0; i < len_; ++i) {
    buf_[i] = buf_[i + count];
  }
}

CrsfParser::Event CrsfParser::decode(std::size_t payload)
{
  const uint8_t * data = buf_ + 3;
  if (buf_[2] == kTypeChannels && payload == kChannelsPayload) {
    // 16 canales de 11 bits, empaquetados desde el bit menos significativo
    uint32_t bits = 0;
    unsigned available = 0;
    std::size_t next = 0;
    for (std::size_t i = 0; i < kChannels; ++i) {
      while (available < 11) {
        bits |= static_cast<uint32_t>(data[next++]) << available;
        available += 8;
      }
      channels_[i] = static_cast<uint16_t>(bits & 0x7FFU);
      bits >>= 11;
      available -= 11;
    }
    return Event::CHANNELS;
  }
  if (buf_[2] == kTypeLink && payload == kLinkPayload) {
    link_quality_ = data[2];   // calidad del enlace de subida, 0 a 100
    return Event::LINK;
  }
  return Event::NONE;
}

}  // namespace drone_fts
