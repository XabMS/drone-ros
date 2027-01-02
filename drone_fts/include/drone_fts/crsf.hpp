// drone_fts — enlace de terminación I-09: tramas CRSF del receptor ExpressLRS. IDAL B.
#pragma once

#include <cstddef>
#include <cstdint>

namespace drone_fts
{

enum class Switch : uint8_t {LOW, MID, HIGH};

/** Posición de un interruptor a partir del valor CRSF (172 a 1811). La banda central no cuenta como ninguna. */
Switch switch_position(uint16_t value);

class CrsfParser
{
public:
  enum class Event : uint8_t {NONE, CHANNELS, LINK};

  static constexpr uint8_t kSync = 0xC8;            ///< Dirección de la controladora de vuelo
  static constexpr uint8_t kTypeChannels = 0x16;
  static constexpr uint8_t kTypeLink = 0x14;
  static constexpr std::size_t kMaxFrame = 64;
  static constexpr std::size_t kChannels = 16;

  /** Procesa un byte. Solo devuelve CHANNELS o LINK al completar una trama con longitud y CRC correctos. */
  Event push(uint8_t byte);

  uint16_t channel(std::size_t i) const {return i < kChannels ? channels_[i] : 0;}
  uint8_t link_quality() const {return link_quality_;}

private:
  Event decode(std::size_t payload);
  void discard(std::size_t count);

  uint8_t buf_[kMaxFrame]{};
  std::size_t len_{0};
  uint16_t channels_[kChannels]{};
  uint8_t link_quality_{0};
};

}  // namespace drone_fts
