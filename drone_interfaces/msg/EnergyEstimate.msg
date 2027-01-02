# R-06 /drone/energy/estimate — energía y viento estimados (mission_manager). BEST_EFFORT, 1 Hz.
builtin_interfaces/Time stamp
float32 remaining_wh          # NaN si no llega el estado de la batería
float32 needed_to_return_wh   # Desde la posición actual, con la carga que lleva y el margen de maniobra
float32 reserve_wh
float32 mission_wh            # Prevista para la misión completa volviendo con la carga, sin la reserva
bool return_required
bool wind_valid               # PX4 está estimando el viento (solo en vuelo)
float32 wind_mps              # Media
float32 wind_from_deg         # Rumbo desde el que sopla
bool wind_exceeded            # Por encima de los límites de AR-004
