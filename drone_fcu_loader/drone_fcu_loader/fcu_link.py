"""Enlace MAVLink con PX4 para cargar y releer geovalla, misión y parámetros. Sin ROS: solo pymavlink.

Las llamadas bloquean hasta terminar o agotar los reintentos y lanzan FcuError si PX4 no responde o rechaza algo.
No emite HEARTBEAT: el latido del companion es el de pilot_confirm_bridge (SR-MSN-006) y otro lo enmascararía.
"""

import os
import struct
import time
from typing import List, Optional, Tuple

os.environ.setdefault('MAVLINK20', '1')   # antes de importar mavutil: la geovalla exige MAVLink 2

from pymavlink import mavutil  # noqa: E402

from drone_fcu_loader.plan import Item, Value  # noqa: E402

M = mavutil.mavlink

COMPONENT_ID = 192          # el 191 es pilot_confirm_bridge; con otro id PX4 no cruza las respuestas entre enlaces
AUTOPILOT = 1
RETRIES = 5
REPLY_TIMEOUT_S = 1.0
TRANSFER_TIMEOUT_S = 20.0

FENCE = M.MAV_MISSION_TYPE_FENCE
MISSION = M.MAV_MISSION_TYPE_MISSION


def plan_ids(frame: bytes) -> Tuple[int, int]:
    """(mission_id, fence_id) de una trama MISSION_CURRENT de MAVLink 2.

    PX4 v1.17 los envía como campos de extensión que pymavlink (2.4.50) aún no conoce, así que se leen de la trama.
    MAVLink 2 recorta los ceros finales de la carga útil: se rellenan antes de leer.
    """
    payload = frame[10:10 + frame[1]].ljust(14, b'\0')
    return struct.unpack_from('<II', payload, 6)   # seq u16, total u16, state u8, mode u8, mission_id u32, fence_id u32


class FcuError(RuntimeError):
    """PX4 no respondió o rechazó la operación."""


class FcuLink:
    def __init__(self, url: str, system_id: int = 1, component_id: int = COMPONENT_ID):
        os.environ['MAVLINK20'] = '1'
        if getattr(mavutil.mavlink, 'WIRE_PROTOCOL_VERSION', '2.0') != '2.0':
            mavutil.set_dialect('common')
        self.conn = mavutil.mavlink_connection(url, source_system=system_id, source_component=component_id)
        self.system_id = system_id
        self.component_id = component_id
        self.armed: Optional[bool] = None
        self.heartbeat_s = 0.0
        self.fence_id: Optional[int] = None      # identificadores que PX4 calcula de lo que tiene cargado
        self.mission_id: Optional[int] = None

    def close(self) -> None:
        self.conn.close()

    # ------------------------------------------------------------------ recepción

    def _recv(self, timeout: float):
        """Siguiente mensaje del autopiloto, o None. Actualiza el estado que llega sin pedirlo."""
        msg = self.conn.recv_match(blocking=timeout > 0, timeout=timeout or None)
        if msg is None or msg.get_srcSystem() != self.system_id or msg.get_srcComponent() != AUTOPILOT:
            return None
        kind = msg.get_type()
        if kind == 'HEARTBEAT':
            self.armed = bool(msg.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED)
            self.heartbeat_s = time.monotonic()
        elif kind == 'MISSION_CURRENT':
            self.mission_id, self.fence_id = plan_ids(bytes(msg.get_msgbuf()))
        return msg

    def poll(self, duration_s: float) -> None:
        """Atiende el enlace durante duration_s para mantener al día el estado."""
        end = time.monotonic() + duration_s
        while time.monotonic() < end:
            self._recv(0.05)

    def wait_plan_ids(self, timeout_s: float) -> bool:
        end = time.monotonic() + timeout_s
        while not (self.fence_id and self.mission_id) and time.monotonic() < end:
            self._recv(0.1)
        return bool(self.fence_id and self.mission_id)

    def connected(self, max_age_s: float = 3.0) -> bool:
        return self.heartbeat_s > 0.0 and time.monotonic() - self.heartbeat_s < max_age_s

    def _wait(self, accept, timeout: float):
        end = time.monotonic() + timeout
        while True:
            left = end - time.monotonic()
            if left <= 0:
                return None
            msg = self._recv(min(left, 0.2))
            if msg is not None and accept(msg):
                return msg

    def _mission_msg(self, msg, kinds, mission_type: int) -> bool:
        return (msg.get_type() in kinds and msg.mission_type == mission_type and
                msg.target_system == self.system_id and msg.target_component == self.component_id)

    # ------------------------------------------------------------------ misión y geovalla

    def upload(self, mission_type: int, items: List[Item]) -> None:
        mav = self.conn.mav
        kinds = ('MISSION_REQUEST_INT', 'MISSION_REQUEST', 'MISSION_ACK')
        deadline = time.monotonic() + TRANSFER_TIMEOUT_S
        last = None
        tries = 0
        while time.monotonic() < deadline:
            if last is None:
                mav.mission_count_send(self.system_id, AUTOPILOT, len(items), mission_type)
            msg = self._wait(lambda m: self._mission_msg(m, kinds, mission_type), REPLY_TIMEOUT_S)
            if msg is None:
                # PX4 repite él mismo la petición de un elemento; si no llegó ni la primera, se repite MISSION_COUNT
                tries += 1
                if tries >= RETRIES:
                    break
                continue
            tries = 0
            if msg.get_type() == 'MISSION_ACK':
                if msg.type != M.MAV_MISSION_ACCEPTED:
                    name = M.enums['MAV_MISSION_RESULT'][msg.type].name
                    raise FcuError(f'PX4 rechazó la carga (tipo {mission_type}): {name}')
                if last != len(items) - 1:
                    raise FcuError(f'PX4 cerró la carga (tipo {mission_type}) sin pedir todos los elementos')
                return
            if not 0 <= msg.seq < len(items):
                raise FcuError(f'PX4 pidió el elemento {msg.seq}, que no existe (tipo {mission_type})')
            last = msg.seq
            it = items[msg.seq]
            mav.mission_item_int_send(self.system_id, AUTOPILOT, msg.seq, it.frame, it.command, 0, 1,
                                      it.param1, 0, 0, 0, it.lat_e7, it.lon_e7, it.alt_m, mission_type)
        raise FcuError(f'PX4 no completó la carga (tipo {mission_type})')

    def download(self, mission_type: int) -> List[Item]:
        mav = self.conn.mav
        count = None
        for _ in range(RETRIES):
            mav.mission_request_list_send(self.system_id, AUTOPILOT, mission_type)
            count = self._wait(lambda m: self._mission_msg(m, ('MISSION_COUNT',), mission_type), REPLY_TIMEOUT_S)
            if count is not None:
                break
        if count is None:
            raise FcuError(f'PX4 no responde a la relectura (tipo {mission_type})')
        items = []
        for seq in range(count.count):
            msg = None
            for _ in range(RETRIES):
                mav.mission_request_int_send(self.system_id, AUTOPILOT, seq, mission_type)
                msg = self._wait(lambda m: self._mission_msg(m, ('MISSION_ITEM_INT',), mission_type) and
                                 m.seq == seq, REPLY_TIMEOUT_S)
                if msg is not None:
                    break
            if msg is None:
                raise FcuError(f'PX4 no devolvió el elemento {seq} (tipo {mission_type})')
            items.append(Item(msg.command, msg.frame, msg.x, msg.y, msg.z, msg.param1))
        mav.mission_ack_send(self.system_id, AUTOPILOT, M.MAV_MISSION_ACCEPTED, mission_type)
        return items

    # ------------------------------------------------------------------ parámetros

    def _param_value(self, name: str, send) -> Value:
        for _ in range(RETRIES):
            send()
            msg = self._wait(lambda m: m.get_type() == 'PARAM_VALUE' and m.param_id == name, REPLY_TIMEOUT_S)
            if msg is not None:
                if msg.param_type == M.MAV_PARAM_TYPE_INT32:   # PX4 envía los enteros byte a byte dentro del float
                    return struct.unpack('<i', struct.pack('<f', msg.param_value))[0]
                return float(msg.param_value)
        raise FcuError(f'PX4 no responde al parámetro {name}')

    def read_param(self, name: str) -> Value:
        return self._param_value(name, lambda: self.conn.mav.param_request_read_send(
            self.system_id, AUTOPILOT, name.encode(), -1))

    def set_param(self, name: str, value: Value) -> Value:
        """Fija un parámetro y devuelve el valor que confirma PX4."""
        if isinstance(value, int):
            raw, kind = struct.unpack('<f', struct.pack('<i', value))[0], M.MAV_PARAM_TYPE_INT32
        else:
            raw, kind = value, M.MAV_PARAM_TYPE_REAL32
        return self._param_value(name, lambda: self.conn.mav.param_set_send(
            self.system_id, AUTOPILOT, name.encode(), raw, kind))
