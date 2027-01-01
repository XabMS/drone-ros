// drone_core — lo que el MSN carga en PX4 antes de armar: geovalla, misión y parámetros (SR-MSN-003).
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "drone_core/mission.hpp"
#include "drone_core/ops_config.hpp"

namespace drone_core
{

struct FcuFence {
  bool inclusion{true};           ///< true: volumen operacional; false: zona prohibida
  std::vector<LatLon> vertices;   ///< Sin repetir el primero al final
};

/** Valores de MAV_CMD que usa la misión cargada. */
namespace mav_cmd
{
constexpr uint16_t kWaypoint = 16;
constexpr uint16_t kReturnToLaunch = 20;
constexpr uint16_t kTakeoff = 22;
}  // namespace mav_cmd

struct FcuMissionItem {
  uint16_t command{0};
  LatLon pos;
  double alt_rel_m{0.0};          ///< Sobre el punto de despegue
};

struct FcuParam {
  std::string name;
  bool is_int{false};
  int32_t int_value{0};
  double real_value{0.0};
};

struct FcuPlan {
  std::string mission_id;
  std::vector<FcuFence> fences;
  std::vector<FcuMissionItem> mission;
  std::vector<FcuParam> params;
  uint32_t hash{0};               ///< CRC32 de todo lo anterior: identifica el plan entre nodos
};

/**
 * Construye el plan a partir de una misión ya validada (validate_mission con ok = true).
 *
 * La misión cargada es la ruta aprobada: despegue, crucero, bajada a la altura de suelta y regreso. No lleva la
 * orden de suelta. El vuelo lo sigue mandando mission_manager con DO_REPOSITION; si el piloto pasa a modo Misión,
 * PX4 recorre la ruta y vuelve sin soltar.
 */
FcuPlan build_fcu_plan(const MissionPlan & plan, const MissionValidation & validation, const OpsConfig & cfg);

/** Altura de suelta de una zona: el centro de su banda. */
double drop_altitude_m(const DropZone & dz);

}  // namespace drone_core
