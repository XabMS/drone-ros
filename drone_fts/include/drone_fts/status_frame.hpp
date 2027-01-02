// drone_fts — trama de estado I-08, del FTS al companion (DOC-06 §6). La comparten el FTS y fts_monitor.
#pragma once

#include <cstddef>
#include <cstdint>

#include "drone_fts/fts_logic.hpp"

namespace drone_fts
{

constexpr std::size_t kStatusFrameBytes = 18;
constexpr uint8_t kStatusFrameVersion = 1;

void encode_status(const FtsStatus & status, uint8_t (& out)[kStatusFrameBytes]);

class StatusFrameParser
{
public:
  /** Procesa un byte. true al completar una trama válida, que queda en status(). */
  bool push(uint8_t byte);
  const FtsStatus & status() const {return status_;}

private:
  uint8_t buf_[kStatusFrameBytes]{};
  std::size_t len_{0};
  FtsStatus status_{};
};

}  // namespace drone_fts
