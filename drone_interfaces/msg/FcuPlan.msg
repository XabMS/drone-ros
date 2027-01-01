# R-08 /drone/fcu/plan — lo que hay que cargar en PX4 antes de armar (mission_manager, SR-MSN-003).
# QoS RELIABLE, TRANSIENT_LOCAL.
string mission_id
uint32 plan_hash           # CRC32 de todo el plan (drone_core::build_fcu_plan)
FcuFence[] fences
FcuMissionItem[] mission
FcuParam[] params
