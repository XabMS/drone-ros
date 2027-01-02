// drone_energy — radio máximo y energía de una misión recta con el modelo de energía (AR-003). No usa datos medidos del dron.
//   drone_energy [clave=valor ...]
// Claves: radius (m; energía con ese radio), payload, speed, cruise_alt, drop_alt y los campos de EnergyModel:
// empty_mass, disk_area, efficiency, drag_linear, drag_cda, aux, battery, reserve, climb, descend, hold, rtl_alt, margin.
// Con wind y from (rumbo desde el que sopla) solo escribe los Wh de esa misión entregando la carga.

#include <cstdio>
#include <exception>
#include <map>
#include <stdexcept>
#include <string>

#include "drone_core/energy.hpp"

using drone_core::Wind;

int main(int argc, char ** argv)
{
  drone_core::EnergyModel m;
  drone_core::EnergyPlan plan;
  plan.cruise_alt_m = 60.0;
  plan.drop_alt_m = 22.5;
  plan.payload_kg = 1.0;
  plan.cruise_speed_mps = 12.0;
  double radius = 1500.0;
  Wind asked{-1.0, 0.0};
  const std::map<std::string, double *> keys{
    {"radius", &radius}, {"wind", &asked.speed_mps}, {"from", &asked.from_deg}, {"payload", &plan.payload_kg}, {"speed", &plan.cruise_speed_mps},
    {"cruise_alt", &plan.cruise_alt_m}, {"drop_alt", &plan.drop_alt_m}, {"empty_mass", &m.empty_mass_kg},
    {"disk_area", &m.disk_area_m2}, {"efficiency", &m.efficiency}, {"drag_linear", &m.drag_linear},
    {"drag_cda", &m.drag_cda_m2}, {"aux", &m.aux_w}, {"battery", &m.battery_wh}, {"reserve", &m.reserve},
    {"climb", &m.climb_mps}, {"descend", &m.descend_mps}, {"hold", &m.drop_hold_s}, {"rtl_alt", &m.rtl_alt_m},
    {"margin", &m.return_margin_s}};
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    const auto eq = arg.find('=');
    const auto it = keys.find(arg.substr(0, eq));
    try {
      if (eq == std::string::npos || it == keys.end()) {
        throw std::invalid_argument(arg);
      }
      *it->second = std::stod(arg.substr(eq + 1));
    } catch (const std::exception &) {
      std::fprintf(stderr, "argumento no válido: %s\n", arg.c_str());
      return 2;
    }
  }
  const auto errors = drone_core::validate_energy_model(m);
  for (const auto & e : errors) {
    std::fprintf(stderr, "%s\n", e.c_str());
  }
  if (!errors.empty() || !(radius > 0.0) || !(plan.cruise_speed_mps > 0.0)) {
    return 2;
  }

  const drone_core::LatLon hub{43.6, 1.44};
  const drone_core::LocalProjection proj(hub);
  const auto energy = [&](double r, double wind) {
      plan.legs = {hub, proj.to_global(0.0, r)};
      const double e = drone_core::mission_energy_wh(m, plan, drone_core::worst_wind_for_mission(m, plan, wind));
      // Volviendo con la carga es lo que exige mission_manager antes de salir: incluye su margen
      return plan.return_with_payload ? e + drone_core::return_margin_wh(m, m.empty_mass_kg + plan.payload_kg, wind) : e;
    };
  if (asked.speed_mps >= 0.0) {
    plan.legs = {hub, proj.to_global(0.0, radius)};
    plan.return_with_payload = false;
    std::printf("%.1f Wh\n", drone_core::mission_energy_wh(m, plan, asked));
    return 0;
  }
  const double usable = m.battery_wh * (1.0 - m.reserve);
  std::printf("Estacionario: %.0f W con carga, %.0f W sin ella. Batería utilizable: %.1f Wh\n",
    drone_core::power_w(m, m.empty_mass_kg + plan.payload_kg, 0.0), drone_core::power_w(m, m.empty_mass_kg, 0.0), usable);
  for (const bool loaded : {false, true}) {
    plan.return_with_payload = loaded;
    for (const double wind : {0.0, 4.0, drone_core::kMaxWindMps}) {
      double lo = 0.0;
      double hi = 50000.0;
      while (hi - lo > 1.0) {
        const double mid = 0.5 * (lo + hi);
        (energy(mid, wind) <= usable ? lo : hi) = mid;
      }
      const double e = energy(radius, wind);
      std::printf("%s, viento de %.0f m/s (peor dirección): radio máximo %5.0f m; a %.0f m gasta %5.1f Wh y queda el %3.0f %%\n",
        loaded ? "exigido en prevuelo (vuelta con la carga)" : "carga entregada                          ", wind, lo, radius, e, 100.0 * (1.0 - e / m.battery_wh));
    }
  }
  return 0;
}
