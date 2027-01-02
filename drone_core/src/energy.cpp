#include "drone_core/energy.hpp"

#include <algorithm>
#include <cmath>
#include <string>

namespace drone_core
{

namespace
{

constexpr double kG = 9.81;
constexpr double kRho = 1.225;

double wh(double power, double seconds) {return power * seconds / 3600.0;}

double norm_deg(double d)
{
  d = std::fmod(d, 360.0);
  return d < 0.0 ? d + 360.0 : d;
}

/** Velocidad respecto al aire (módulo) al volar de a hacia b. */
double airspeed(const LatLon & a, const LatLon & b, double ground_speed_mps, const Wind & wind)
{
  const LocalProjection proj(a);
  double e = 0.0;
  double n = 0.0;
  proj.to_local(b, e, n);
  const double d = std::hypot(e, n);
  if (d < 1e-6) {
    return wind.speed_mps;
  }
  // El aire se mueve en sentido contrario a from_deg: restarlo equivale a sumar la componente DESDE
  const double from = wind.from_deg * kDegToRad;
  return std::hypot(e / d * ground_speed_mps + wind.speed_mps * std::sin(from),
           n / d * ground_speed_mps + wind.speed_mps * std::cos(from));
}

}  // namespace

std::vector<std::string> validate_energy_model(const EnergyModel & m)
{
  std::vector<std::string> e;
  const auto positive = [&e](double v, const char * name) {
      if (!(std::isfinite(v) && v > 0.0)) {
        e.push_back(std::string(name) + " debe ser positivo");
      }
    };
  positive(m.empty_mass_kg, "empty_mass_kg");
  positive(m.disk_area_m2, "disk_area_m2");
  positive(m.battery_wh, "battery_wh");
  positive(m.climb_mps, "climb_mps");
  positive(m.descend_mps, "descend_mps");
  if (!(m.efficiency > 0.0 && m.efficiency <= 1.0)) {
    e.push_back("efficiency debe estar en (0, 1]");
  }
  if (!(m.reserve >= 0.2 && m.reserve < 1.0)) {
    e.push_back("reserve debe estar en [0.2, 1) (AR-003)");
  }
  if (!(m.drag_linear >= 0.0 && m.drag_cda_m2 >= 0.0 && m.aux_w >= 0.0 && m.drop_hold_s >= 0.0 && m.return_margin_s >= 0.0 &&
    m.rtl_alt_m >= 0.0)) {
    e.push_back("drag_linear, drag_cda_m2, aux_w, drop_hold_s, return_margin_s y rtl_alt_m no pueden ser negativos");
  }
  return e;
}

double power_w(const EnergyModel & m, double mass_kg, double airspeed_mps)
{
  const double drag = m.drag_linear * airspeed_mps + 0.5 * kRho * m.drag_cda_m2 * airspeed_mps * airspeed_mps;
  const double thrust = std::hypot(mass_kg * kG, drag);
  const double axial = airspeed_mps * drag / thrust;               // componente del aire a lo largo del empuje
  const double plane = airspeed_mps * mass_kg * kG / thrust;
  double vi = std::sqrt(thrust / (2.0 * kRho * m.disk_area_m2));
  for (int i = 0; i < 50; ++i) {
    vi = 0.5 * vi + 0.5 * thrust / (2.0 * kRho * m.disk_area_m2 * std::hypot(plane, axial + vi));
  }
  return thrust * (vi + axial) / m.efficiency + m.aux_w;
}

double leg_energy_wh(
  const EnergyModel & m, const LatLon & a, const LatLon & b, double ground_speed_mps, double mass_kg, const Wind & wind)
{
  return wh(power_w(m, mass_kg, airspeed(a, b, ground_speed_mps, wind)), haversine_m(a, b) / ground_speed_mps);
}

double vertical_energy_wh(const EnergyModel & m, double height_change_m, double mass_kg, double wind_mps)
{
  const double hover = power_w(m, mass_kg, wind_mps);
  if (height_change_m >= 0.0) {
    return wh(hover + mass_kg * kG * m.climb_mps / m.efficiency, height_change_m / m.climb_mps);
  }
  return wh(hover, -height_change_m / m.descend_mps);
}

double return_energy_wh(
  const EnergyModel & m, const EnergyPlan & plan, const LatLon & pos, double height_m, double mass_kg, const Wind & wind)
{
  const double top = std::max(height_m, m.rtl_alt_m);
  return vertical_energy_wh(m, top - height_m, mass_kg, wind.speed_mps) +
         leg_energy_wh(m, pos, plan.legs.front(), plan.cruise_speed_mps, mass_kg, wind) +
         vertical_energy_wh(m, -top, mass_kg, wind.speed_mps);
}

double return_margin_wh(const EnergyModel & m, double mass_kg, double wind_mps)
{
  return wh(power_w(m, mass_kg, wind_mps), m.return_margin_s);
}

double mission_energy_wh(const EnergyModel & m, const EnergyPlan & plan, const Wind & wind)
{
  const double mass = m.empty_mass_kg + plan.payload_kg;
  double e = vertical_energy_wh(m, plan.cruise_alt_m, mass, wind.speed_mps);
  for (std::size_t i = 1; i < plan.legs.size(); ++i) {
    e += leg_energy_wh(m, plan.legs[i - 1], plan.legs[i], plan.cruise_speed_mps, mass, wind);
  }
  e += vertical_energy_wh(m, plan.drop_alt_m - plan.cruise_alt_m, mass, wind.speed_mps);
  e += wh(power_w(m, mass, wind.speed_mps), m.drop_hold_s);
  return e + return_energy_wh(m, plan, plan.legs.back(), plan.drop_alt_m,
           plan.return_with_payload ? mass : m.empty_mass_kg, wind);
}

Wind worst_wind_for_mission(const EnergyModel & m, const EnergyPlan & plan, double speed_mps)
{
  Wind worst{speed_mps, 0.0};
  double most = 0.0;
  for (int deg = 0; deg < 360; deg += 10) {
    const Wind w{speed_mps, static_cast<double>(deg)};
    const double e = mission_energy_wh(m, plan, w);
    if (e > most) {
      most = e;
      worst = w;
    }
  }
  return worst;
}

Wind worst_wind_for_return(const EnergyPlan & plan, const LatLon & pos, double speed_mps)
{
  const LocalProjection proj(pos);
  double e = 0.0;
  double n = 0.0;
  proj.to_local(plan.legs.front(), e, n);
  return Wind{speed_mps, norm_deg(std::atan2(e, n) / kDegToRad)};
}

void WindMonitor::update(double north_mps, double east_mps, double now_s)
{
  if (!std::isfinite(north_mps) || !std::isfinite(east_mps)) {
    return;
  }
  instant_ = std::hypot(north_mps, east_mps);
  if (!valid_) {
    north_ = north_mps;
    east_ = east_mps;
    valid_ = true;
  } else {
    const double a = 1.0 - std::exp(-std::max(now_s - last_s_, 0.0) / average_s_);
    north_ += a * (north_mps - north_);
    east_ += a * (east_mps - east_);
  }
  last_s_ = now_s;
}

Wind WindMonitor::sustained() const
{
  return valid_ ? Wind{std::hypot(north_, east_), norm_deg(std::atan2(-east_, -north_) / kDegToRad)} : Wind{};
}

bool WindMonitor::exceeded() const
{
  return valid_ && (sustained().speed_mps > kMaxWindMps + margin_ || instant_ > kMaxGustMps + margin_);
}

}  // namespace drone_core
