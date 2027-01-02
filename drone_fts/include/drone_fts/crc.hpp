// drone_fts — sumas de control. Sin tablas ni memoria dinámica: pensado para el microcontrolador del FTS.
#pragma once

#include <cstddef>
#include <cstdint>

namespace drone_fts
{

/** CRC-32 (IEEE 802.3): identifica el volumen de contingencia (SR-FTS-006). */
uint32_t crc32(const uint8_t * data, std::size_t len);

/** CRC-16/CCITT-FALSE (polinomio 0x1021, inicial 0xFFFF): tramas de estado I-08. */
uint16_t crc16_ccitt(const uint8_t * data, std::size_t len);

/** CRC-8 DVB-S2 (polinomio 0xD5, inicial 0): tramas CRSF de I-09. */
uint8_t crc8_dvb_s2(const uint8_t * data, std::size_t len);

}  // namespace drone_fts
