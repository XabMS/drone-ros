#include "drone_fts/assessment.hpp"

namespace drone_fts
{

std::string unhealthy_reason(bool receiving, const FtsStatus & s)
{
  if (!receiving) {
    return "sin datos";
  }
  if (s.state == FtsState::TRIGGERED) {
    return "disparado";
  }
  if (!s.volume_ok) {
    return "volumen de contingencia no válido";
  }
  if (!s.battery_ok) {
    return "batería baja";
  }
  if (!s.gnss_ok) {
    return "sin GNSS";
  }
  if (s.state != FtsState::ARMED) {
    return s.test_done ? "sin armar" : "falta la prueba de prevuelo";
  }
  return "";
}

}  // namespace drone_fts
