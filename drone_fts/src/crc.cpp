#include "drone_fts/crc.hpp"

namespace drone_fts
{

uint32_t crc32(const uint8_t * data, std::size_t len)
{
  uint32_t crc = 0xFFFFFFFFU;
  for (std::size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (int k = 0; k < 8; ++k) {
      crc = (crc & 1U) ? (0xEDB88320U ^ (crc >> 1)) : (crc >> 1);
    }
  }
  return crc ^ 0xFFFFFFFFU;
}

uint16_t crc16_ccitt(const uint8_t * data, std::size_t len)
{
  uint32_t crc = 0xFFFFU;
  for (std::size_t i = 0; i < len; ++i) {
    crc ^= static_cast<uint32_t>(data[i]) << 8;
    for (int k = 0; k < 8; ++k) {
      crc = (crc & 0x8000U) ? ((crc << 1) ^ 0x1021U) : (crc << 1);
    }
    crc &= 0xFFFFU;
  }
  return static_cast<uint16_t>(crc);
}

uint8_t crc8_dvb_s2(const uint8_t * data, std::size_t len)
{
  uint32_t crc = 0;
  for (std::size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (int k = 0; k < 8; ++k) {
      crc = (crc & 0x80U) ? ((crc << 1) ^ 0xD5U) : (crc << 1);
    }
    crc &= 0xFFU;
  }
  return static_cast<uint8_t>(crc);
}

}  // namespace drone_fts
