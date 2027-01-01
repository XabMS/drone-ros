#include "drone_core/fcu_plan.hpp"

#include <cmath>
#include <cstdio>

namespace drone_core
{

namespace
{

std::vector<LatLon> open_ring(const std::vector<LatLon> & ring)
{
  std::vector<LatLon> r = ring;
  // GeoJSON repite el primer vértice al final; en PX4 sería un lado de longitud cero
  while (r.size() > 1 && r.front().lat_deg == r.back().lat_deg && r.front().lon_deg == r.back().lon_deg) {
    r.pop_back();
  }
  return r;
}

FcuParam int_param(const std::string & name, int32_t value)
{
  FcuParam p;
  p.name = name;
  p.is_int = true;
  p.int_value = value;
  return p;
}

FcuParam real_param(const std::string & name, double value)
{
  FcuParam p;
  p.name = name;
  p.real_value = value;
  return p;
}

int32_t deg_to_e7(double deg)
{
  return static_cast<int32_t>(std::lround(deg * 1e7));
}

void append(std::string & out, double a, double b)
{
  char buf[64];
  std::snprintf(buf, sizeof(buf), "%.7f,%.7f;", a, b);
  out += buf;
}

uint32_t plan_hash(const FcuPlan & plan)
{
  std::string canon = plan.mission_id + "|";
  for (const FcuFence & f : plan.fences) {
    canon += f.inclusion ? "I" : "E";
    for (const LatLon & v : f.vertices) {
      append(canon, v.lat_deg, v.lon_deg);
    }
  }
  for (const FcuMissionItem & i : plan.mission) {
    canon += "|" + std::to_string(i.command) + ":";
    append(canon, i.pos.lat_deg, i.pos.lon_deg);
    append(canon, i.alt_rel_m, 0.0);
  }
  for (const FcuParam & p : plan.params) {
    canon += "|" + p.name + "=";
    if (p.is_int) {
      canon += std::to_string(p.int_value);
    } else {
      append(canon, p.real_value, 0.0);
    }
  }
  return crc32(canon);
}

}  // namespace

double drop_altitude_m(const DropZone & dz)
{
  return 0.5 * (dz.alt_min_m + dz.alt_max_m);
}

FcuPlan build_fcu_plan(const MissionPlan & plan, const MissionValidation & validation, const OpsConfig & cfg)
{
  FcuPlan out;
  out.mission_id = plan.id;

  out.fences.push_back(FcuFence{true, open_ring(cfg.operational_volume)});
  for (const PolygonZone & z : cfg.no_fly) {
    out.fences.push_back(FcuFence{false, open_ring(z.polygon)});
  }

  const DropZone & dz = validation.drop_zone;
  out.mission.push_back(FcuMissionItem{mav_cmd::kTakeoff, cfg.hub, plan.cruise_alt_m});
  for (const LatLon & p : plan.route) {
    out.mission.push_back(FcuMissionItem{mav_cmd::kWaypoint, p, plan.cruise_alt_m});
  }
  out.mission.push_back(FcuMissionItem{mav_cmd::kWaypoint, dz.center, plan.cruise_alt_m});
  out.mission.push_back(FcuMissionItem{mav_cmd::kWaypoint, dz.center, drop_altitude_m(dz)});
  out.mission.push_back(FcuMissionItem{mav_cmd::kReturnToLaunch, LatLon{}, 0.0});

  // Zona de suelta de drop_guard (SR-FMS-007)
  out.params.push_back(int_param("DG_LAT_E7", deg_to_e7(dz.center.lat_deg)));
  out.params.push_back(int_param("DG_LON_E7", deg_to_e7(dz.center.lon_deg)));
  out.params.push_back(real_param("DG_RADIUS", dz.radius_m));
  out.params.push_back(real_param("DG_ALT_MIN", dz.alt_min_m));
  out.params.push_back(real_param("DG_ALT_MAX", dz.alt_max_m));
  out.params.push_back(int_param("DG_ZONE_HASH", static_cast<int32_t>(drop_zone_hash(dz))));
  out.params.push_back(int_param("DG_ENABLE", 1));
  // Contención y contingencias. Los valores por defecto de PX4 no cumplen estos requisitos
  out.params.push_back(int_param("GF_ACTION", 3));                            // regreso al salir (SR-FMS-001)
  out.params.push_back(real_param("GF_MAX_VER_DIST", cfg.max_height_agl_m));  // altura máxima (SR-FMS-002)
  // Velocidad máxima (SR-FMS-011-D). MPC_XY_VEL_ALL va antes: si es positivo, PX4 reescribe con él MPC_XY_VEL_MAX
  out.params.push_back(real_param("MPC_XY_VEL_ALL", -10.0));
  out.params.push_back(real_param("MPC_XY_VEL_MAX", cfg.max_ground_speed_mps));
  // Después del tope: PX4 recorta el crucero si lo supera
  out.params.push_back(real_param("MPC_XY_CRUISE", cfg.cruise_speed_mps));
  out.params.push_back(int_param("NAV_DLL_ACT", 2));                          // regreso sin C2 (SR-FMS-004)
  out.params.push_back(int_param("COM_LOW_BAT_ACT", 3));                      // batería (SR-FMS-006)
  out.params.push_back(int_param("COM_RCL_EXCEPT", 3));                       // sin RC en Misión y Hold (DOC-06 §5)

  out.hash = plan_hash(out);
  return out;
}

}  // namespace drone_core
