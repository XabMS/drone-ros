# R-09 /drone/fcu/load_status — resultado de la carga y la relectura en PX4 (fcu_loader, SR-MSN-003). 1 Hz y al cambiar.
# QoS RELIABLE, TRANSIENT_LOCAL.
builtin_interfaces/Time stamp
uint8 STATE_IDLE = 0       # Sin plan, o a la espera de PX4
uint8 STATE_LOADING = 1
uint8 STATE_VERIFIED = 2   # Lo que hay en PX4 coincide con el plan
uint8 STATE_FAILED = 3
uint8 STATE_MODIFIED = 4   # Algo de lo verificado cambió después en PX4
uint8 state
uint32 plan_hash           # Plan al que se refiere el estado
string message
