// drone_mission — vigilancia de nodos (SR-MSN-009) y regreso si cae mission_manager (SR-MSN-013-D). IDAL C.
//
// C++ puro, sin ROS. El nodo health_monitor lo ejecuta en un proceso distinto del de mission_manager.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "drone_mission/mission_state_machine.hpp"

namespace drone_mission
{

struct NodeStatus {
  std::string name;
  double age_s{0.0};      ///< Desde su último mensaje, o desde el inicio de la vigilancia si no ha enviado ninguno
  bool healthy{false};
};

/** Edad del último mensaje de cada nodo vigilado. */
class NodeWatch
{
public:
  /** startup_grace_s: margen para el primer mensaje, mientras arrancan los demás nodos. */
  NodeWatch(const std::vector<std::string> & names, double timeout_s, double startup_grace_s, double now_s);

  /** Mensaje recibido de un nodo. Ignora los nodos que no se vigilan. */
  void beat(const std::string & name, double now_s);
  std::vector<NodeStatus> status(double now_s) const;

private:
  struct Entry {
    std::string name;
    double last_s;
    bool seen;
  };
  std::vector<Entry> nodes_;
  double timeout_s_;
  double startup_grace_s_;
};

struct ReturnGuardParams {
  double mission_timeout_s{2.0};  ///< Sin MissionState durante más de esto: mission_manager inactivo (publica a 2 Hz)
  double resend_s{2.0};           ///< Reenvío de RTL mientras PX4 no cambie de modo
};

struct VehicleInputs {
  bool status_valid{false};       ///< vehicle_status recibido recientemente
  bool armed{false};
  uint8_t nav_state{0};
  bool landed{false};             ///< false también si aún no se sabe: manda el estado de la misión
};

/**
 * Decide cuándo ordenar el regreso porque mission_manager ha caído en vuelo.
 *
 * Solo actúa si mission_manager estaba al mando (ARMING a RETURN). Si ya había pasado a CONTINGENCY mandan PX4 o el
 * piloto. Tras ver el regreso, o si el piloto toma el control, no vuelve a ordenar nada hasta el desarmado.
 */
class ReturnGuard
{
public:
  enum class Phase : uint8_t {WATCHING, ORDERING, DONE};

  explicit ReturnGuard(const ReturnGuardParams & params);

  void on_mission_state(State state, double now_s);

  /** true: hay que enviar RTL ahora. */
  bool step(const VehicleInputs & in, double now_s);

  Phase phase() const {return phase_;}
  /** true si en este vuelo se ha enviado algún RTL por la caída de mission_manager. */
  bool return_ordered() const {return ordered_;}

private:
  ReturnGuardParams p_;
  Phase phase_{Phase::WATCHING};
  bool in_command_{false};        ///< mission_manager llevaba el vuelo en su último estado
  bool restarted_{false};         ///< volvió a PREFLIGHT con el vuelo en curso: se reinició y perdió la misión
  bool ordered_{false};
  State last_state_{State::PREFLIGHT};
  double last_state_s_{0.0};
  double last_sent_s_{-1e9};
};

}  // namespace drone_mission
