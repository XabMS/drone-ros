// drone_core — energía y viento de una misión (SR-MSN-004, SR-MSN-005 y SR-MSN-007).
//
// Potencia en vuelo estacionario o de avance uniforme con la teoría de cantidad de movimiento (Glauert) y un rendimiento
// global. Los valores por defecto son ESTIMACIONES para el X500 V2 (DOC-08 §4): hay que recalibrarlos en banco y en vuelo.
#pragma once

#include <string>
#include <vector>

#include "drone_core/geo.hpp"
#include "drone_core/ops_config.hpp"

namespace drone_core
{

/** Viento sostenido máximo de operación (AR-004). La ráfaga máxima es kMaxGustMps. */
constexpr double kMaxWindMps = 8.0;

/** Viento medio. from_deg es el rumbo DESDE el que sopla, como en un parte meteorológico. */
struct Wind {
  double speed_mps{0.0};
  double from_deg{0.0};
};

struct EnergyModel {
  double empty_mass_kg{2.0};     ///< En orden de vuelo, sin carga
  double disk_area_m2{0.2027};   ///< Área total de los rotores: 4 hélices de 10 pulgadas
  double efficiency{0.45};       ///< Potencia aerodinámica ideal entre potencia eléctrica
  double drag_linear{0.3};       ///< N por m/s respecto al aire
  double drag_cda_m2{0.03};      ///< Área equivalente de arrastre
  double aux_w{15.0};            ///< Aviónica, companion y radio
  double battery_wh{74.0};       ///< 4S 5000 mAh
  double reserve{0.2};           ///< Fracción de la batería que debe quedar al aterrizar (AR-003)
  double climb_mps{1.9};         ///< Medias en SITL, con arranque y toma incluidos
  double descend_mps{1.2};
  double rtl_alt_m{30.0};        ///< RTL_RETURN_ALT de PX4: si está más bajo, sube a esta altura para volver
  double drop_hold_s{30.0};      ///< Espera prevista sobre la zona: confirmación del piloto y suelta
  double return_margin_s{25.0};  ///< Detectar, frenar, dar la vuelta, frenar sobre el hub y desarmar: unos 20 s en SITL
};

/** Motivo por el que el modelo no es utilizable (vacío = válido). */
std::vector<std::string> validate_energy_model(const EnergyModel & m);

/** Potencia eléctrica (W) en vuelo horizontal uniforme o estacionario. */
double power_w(const EnergyModel & m, double mass_kg, double airspeed_mps);

/** Energía (Wh) de un tramo horizontal a velocidad constante respecto al suelo. */
double leg_energy_wh(
  const EnergyModel & m, const LatLon & a, const LatLon & b, double ground_speed_mps, double mass_kg, const Wind & wind);

/** Energía (Wh) de un cambio de altura. La subida cuenta el trabajo contra el peso; la bajada no recupera nada. */
double vertical_energy_wh(const EnergyModel & m, double height_change_m, double mass_kg, double wind_mps);

/** Datos de la misión que hacen falta para estimar la energía. */
struct EnergyPlan {
  std::vector<LatLon> legs;      ///< hub, ruta..., centro de la zona de suelta
  double cruise_alt_m{0.0};
  double drop_alt_m{0.0};
  double payload_kg{0.0};
  double cruise_speed_mps{0.0};
  bool return_with_payload{true};  ///< La suelta puede no producirse: el prevuelo cuenta la vuelta con la carga
};

/** Energía (Wh) de la misión completa, sin la reserva. */
double mission_energy_wh(const EnergyModel & m, const EnergyPlan & plan, const Wind & wind);

/** Energía (Wh) para volver al hub y aterrizar desde una posición y altura sobre el hub. */
double return_energy_wh(
  const EnergyModel & m, const EnergyPlan & plan, const LatLon & pos, double height_m, double mass_kg, const Wind & wind);

/** Energía (Wh) que se suma a la de volver para decidir: lo que el vuelo en línea recta no cuenta (return_margin_s). */
double return_margin_wh(const EnergyModel & m, double mass_kg, double wind_mps);

/** Dirección del viento con la que la misión gasta más, para una velocidad dada. */
Wind worst_wind_for_mission(const EnergyModel & m, const EnergyPlan & plan, double speed_mps);

/** Viento en contra en el regreso al hub desde pos: el peor caso para volver. */
Wind worst_wind_for_return(const EnergyPlan & plan, const LatLon & pos, double speed_mps);

/** Vigila el viento estimado en vuelo frente a AR-004. El margen cubre el error de la estimación. */
class WindMonitor
{
public:
  explicit WindMonitor(double margin_mps, double average_s = 10.0)
  : margin_(margin_mps), average_s_(average_s) {}

  /** Componentes hacia las que se mueve el aire (como el tópico wind de PX4). */
  void update(double north_mps, double east_mps, double now_s);
  void reset() {valid_ = false;}

  /** Media móvil exponencial. */
  Wind sustained() const;
  /** Última estimación sin filtrar. */
  double instant_mps() const {return instant_;}
  bool exceeded() const;

private:
  double margin_;
  double average_s_;
  bool valid_{false};
  double last_s_{0.0};
  double north_{0.0};
  double east_{0.0};
  double instant_{0.0};
};

}  // namespace drone_core
