// drone_fts — lógica de terminación de vuelo (SR-FTS-001 a 008). IDAL B.
//
// C++ puro sin memoria dinámica, sin coma flotante, sin excepciones y sin dependencias: es el código que irá al
// microcontrolador del FTS. En simulación lo ejecuta fts_sim, un proceso propio sin ROS 2 ni PX4.
//
// Secuencia de uso:
//   1. Prueba de prevuelo: con el canal A (armado) en reposo, mantener el canal B (terminación). Recorre la misma
//      cadena que un disparo, sin activar el corte (SR-FTS-007).
//   2. Armado: soltar B y pasar A a activo. Exige la prueba hecha, GNSS y batería buenos y estar dentro del volumen.
//   3. Disparo: B mantenido con A activo, o N posiciones válidas seguidas fuera del volumen. Queda enclavado hasta
//      apagar el FTS.
// Perder el enlace, el GNSS o la batería no corta nunca los motores (ADR-004, SR-FTS-005 y 008): solo se informa.
#pragma once

#include <cstdint>

#include "drone_fts/crsf.hpp"
#include "drone_fts/volume.hpp"

namespace drone_fts
{

/** Valores de la trama I-08 (DOC-06 §6). */
enum class FtsState : uint8_t {DISARMED = 0, ARMED = 1, TRIGGERED = 2, FAULT = 3};
enum class Cause : uint8_t {NONE = 0, PILOT = 1, VOLUME = 2};

struct FtsParams {
  uint32_t hold_ms{500};             ///< Tiempo que debe mantenerse cualquier orden de un interruptor
  uint32_t rc_gap_ms{250};           ///< Hueco máximo entre tramas para que una orden siga contando como mantenida
  uint32_t link_timeout_ms{1000};    ///< Sin tramas durante más de esto: enlace perdido
  uint8_t outside_count{5};          ///< Posiciones válidas seguidas fuera del volumen para disparar
  uint32_t gnss_timeout_ms{1000};    ///< Sin posición válida durante más de esto: GNSS perdido y cuenta a cero
  uint8_t min_satellites{6};
  uint32_t max_hacc_mm{10000};
  uint16_t min_battery_mv{6800};     ///< Batería propia de 2 celdas a 3,4 V por celda
  uint32_t battery_timeout_ms{2000};
  uint32_t volume_check_ms{1000};    ///< Periodo de comprobación de la memoria del volumen
};

struct GnssFix {
  uint8_t fix_type{0};               ///< 3 = solución 3D
  uint8_t satellites{0};
  int32_t lat_e7{0};
  int32_t lon_e7{0};
  int32_t alt_amsl_mm{0};
  uint32_t hacc_mm{0};
};

struct FtsStatus {
  FtsState state{FtsState::DISARMED};
  Cause cause{Cause::NONE};
  uint8_t fix_type{0};
  uint8_t satellites{0};
  bool inside{false};
  uint16_t battery_mv{0};
  uint8_t link_quality{0};
  bool test_done{false};
  bool link_ok{false};
  bool gnss_ok{false};
  bool battery_ok{false};
  bool volume_ok{false};
  bool armed{false};                 ///< También con state = FAULT: el disparo manual sigue disponible
  uint32_t volume_hash{0};
};

class FtsLogic
{
public:
  FtsLogic(const FtsParams & params, const Volume & volume);

  /** Trama de canales válida (CRC correcto) recibida por I-09. */
  void on_switches(Switch arm, Switch fire, uint32_t now_ms);
  void on_link_quality(uint8_t percent) {link_quality_ = percent;}
  void on_gnss(const GnssFix & fix, uint32_t now_ms);
  void on_battery(uint16_t millivolts, uint32_t now_ms);

  /** Vigilancias periódicas; llamar al menos cada 10 ms. El disparo no depende de ella: lo deciden on_*. */
  void tick(uint32_t now_ms);

  /** true: cortar la alimentación de los motores. Enclavado. */
  bool cut() const {return cause_ != Cause::NONE;}
  FtsStatus status() const;

private:
  /** Tiempo que lleva un interruptor en una posición, sin huecos. */
  struct Hold {
    bool active{false};
    uint32_t since_ms{0};

    bool update(bool now_active, uint32_t now_ms, uint32_t hold_ms);
  };

  bool ready_to_arm() const;

  FtsParams p_;
  const Volume * volume_;

  bool armed_{false};
  Cause cause_{Cause::NONE};
  bool test_done_{false};            ///< Exige A en reposo: así tampoco arma por encenderse con A puesto

  Hold arm_on_;
  Hold arm_off_;
  Hold fire_on_;
  bool rc_seen_{false};
  uint32_t last_rc_ms_{0};
  bool link_ok_{false};
  uint8_t link_quality_{0};

  GnssFix fix_{};
  bool gnss_ok_{false};
  uint32_t last_valid_fix_ms_{0};
  bool inside_{false};
  uint8_t outside_{0};

  uint16_t battery_mv_{0};
  bool battery_ok_{false};
  uint32_t last_battery_ms_{0};

  bool volume_ok_{false};
  uint32_t last_volume_check_ms_{0};
};

}  // namespace drone_fts
