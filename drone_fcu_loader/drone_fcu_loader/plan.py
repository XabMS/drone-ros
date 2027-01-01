"""Plan que se carga en PX4 y su comparación con lo releído (SR-MSN-003). Python puro: sin ROS ni MAVLink.

El plan lo construye drone_core::build_fcu_plan (C++) a partir de la configuración y de la misión ya validadas. Aquí solo
se traduce a elementos del protocolo de misión y se compara; no se vuelve a leer ningún fichero de operación.
"""

import math
from dataclasses import dataclass, field
from typing import Dict, List, Tuple, Union

# MAV_CMD
CMD_WAYPOINT = 16
CMD_RTL = 20
CMD_TAKEOFF = 22
CMD_FENCE_INCLUSION = 5001
CMD_FENCE_EXCLUSION = 5002
# MAV_FRAME
FRAME_MISSION = 2   # elementos sin posición
FRAME_GLOBAL_INT = 5
FRAME_GLOBAL_RELATIVE_ALT_INT = 6
RELATIVE_FRAMES = (3, FRAME_GLOBAL_RELATIVE_ALT_INT)   # PX4 devuelve la variante sin _INT
GLOBAL_FRAMES = (0, FRAME_GLOBAL_INT)

POS_TOL_E7 = 2         # PX4 guarda la posición en double y la trunca al devolverla: 2 unidades son 2 cm
ALT_TOL_M = 0.01
PARAM_REL_TOL = 1e-6   # los parámetros reales viajan como float32

Value = Union[int, float]


@dataclass(frozen=True)
class Item:
    command: int
    frame: int
    lat_e7: int = 0
    lon_e7: int = 0
    alt_m: float = 0.0
    param1: float = 0.0


@dataclass
class FcuPlan:
    plan_hash: int
    # (inclusión, [(lat, lon), ...]) sin repetir el primer vértice
    fences: List[Tuple[bool, List[Tuple[float, float]]]] = field(default_factory=list)
    # (MAV_CMD, lat, lon, altura sobre el despegue)
    mission: List[Tuple[int, float, float, float]] = field(default_factory=list)
    params: Dict[str, Value] = field(default_factory=dict)   # int -> INT32, float -> REAL32

    def fence_items(self) -> List[Item]:
        items = []
        for inclusion, vertices in self.fences:
            command = CMD_FENCE_INCLUSION if inclusion else CMD_FENCE_EXCLUSION
            items += [Item(command, FRAME_GLOBAL_INT, e7(lat), e7(lon), 0.0, float(len(vertices)))
                      for lat, lon in vertices]
        return items

    def mission_items(self) -> List[Item]:
        items = []
        for command, lat, lon, alt in self.mission:
            if command == CMD_RTL:
                items.append(Item(command, FRAME_MISSION))   # PX4 lo rechaza con cualquier otro marco
            else:
                items.append(Item(command, FRAME_GLOBAL_RELATIVE_ALT_INT, e7(lat), e7(lon), alt))
        return items

    def problems(self) -> List[str]:
        """Motivos por los que el plan no se puede cargar. Sin geovalla de inclusión no hay contención."""
        found = []
        if not any(inclusion for inclusion, _ in self.fences):
            found.append('plan sin volumen operacional')
        if any(len(vertices) < 3 for _, vertices in self.fences):
            found.append('polígono con menos de 3 vértices')
        if not self.mission:
            found.append('plan sin misión')
        if not self.params:
            found.append('plan sin parámetros')
        return found


def e7(degrees: float) -> int:
    return round(degrees * 1e7)


def _same_frame(a: int, b: int) -> bool:
    return a == b or any(a in group and b in group for group in (RELATIVE_FRAMES, GLOBAL_FRAMES))


def compare_items(what: str, sent: List[Item], read: List[Item]) -> List[str]:
    """Diferencias entre lo enviado y lo releído (vacío = coincide)."""
    if len(sent) != len(read):
        return [f'{what}: {len(read)} elementos releídos, se enviaron {len(sent)}']
    diffs = []
    for i, (s, r) in enumerate(zip(sent, read)):
        if s.command != r.command:
            diffs.append(f'{what} {i}: comando {r.command}, se envió {s.command}')
            continue
        if s.command == CMD_RTL:
            continue   # no lleva posición
        if not _same_frame(s.frame, r.frame):
            diffs.append(f'{what} {i}: marco {r.frame}, se envió {s.frame}')
        if abs(s.lat_e7 - r.lat_e7) > POS_TOL_E7 or abs(s.lon_e7 - r.lon_e7) > POS_TOL_E7:
            diffs.append(f'{what} {i}: posición distinta')
        is_fence = s.command in (CMD_FENCE_INCLUSION, CMD_FENCE_EXCLUSION)
        if is_fence and s.param1 != r.param1:
            diffs.append(f'{what} {i}: {r.param1:.0f} vértices, se enviaron {s.param1:.0f}')
        if not is_fence and not abs(s.alt_m - r.alt_m) <= ALT_TOL_M:
            diffs.append(f'{what} {i}: altura {r.alt_m:.2f} m, se envió {s.alt_m:.2f} m')
    return diffs


def param_matches(wanted: Value, got: Value) -> bool:
    if isinstance(wanted, int) != isinstance(got, int):
        return False
    if isinstance(wanted, int):
        return wanted == got
    return math.isclose(wanted, got, rel_tol=PARAM_REL_TOL, abs_tol=1e-6)
