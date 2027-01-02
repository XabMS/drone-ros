# R-11 /drone/fts/status — estado del FTS recibido por I-08 (fts_monitor, 5 Hz). Solo lectura: nadie puede mandar al FTS por aquí.
builtin_interfaces/Time stamp
bool receiving                 # llegan tramas válidas; si es false, los demás campos del FTS son los últimos recibidos
bool healthy                   # armado, con batería, GNSS y volumen correctos y sin disparar (SR-MSN-010)
string reason                  # por qué no está sano; vacío si lo está
uint8 STATE_DISARMED = 0
uint8 STATE_ARMED = 1
uint8 STATE_TRIGGERED = 2
uint8 STATE_FAULT = 3
uint8 state
uint8 CAUSE_NONE = 0
uint8 CAUSE_PILOT = 1
uint8 CAUSE_VOLUME = 2
uint8 cause
bool link_ok                   # enlace propio con el emisor de tierra (I-09)
uint8 link_quality             # 0 a 100
bool gnss_ok
uint8 satellites
bool inside                    # su posición está dentro del volumen de contingencia
float32 battery_v
bool test_done                 # prueba de prevuelo hecha desde que se encendió (SR-FTS-007)
uint32 volume_hash             # debe coincidir con ActiveConfig.contingency_hash (SR-FTS-006)
