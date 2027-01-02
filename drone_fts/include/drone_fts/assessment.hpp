// drone_fts — valoración en el companion del estado que envía el FTS (SR-MSN-010). IDAL C.
#pragma once

#include <string>

#include "drone_fts/fts_logic.hpp"

namespace drone_fts
{

/**
 * Motivo por el que el FTS no protege el vuelo, o vacío si está armado y sano.
 *
 * La pérdida del enlace I-09 no cuenta: el disparo automático sigue activo. En prevuelo la exige mission_manager
 * aparte (link_ok).
 */
std::string unhealthy_reason(bool receiving, const FtsStatus & status);

}  // namespace drone_fts
