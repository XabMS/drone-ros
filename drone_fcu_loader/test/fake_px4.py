"""PX4 simulado para los tests: protocolo de misión, parámetros y MISSION_CURRENT con los identificadores de plan."""
import os
import struct
import threading
import time
import zlib

os.environ.setdefault('MAVLINK20', '1')

from pymavlink import mavutil  # noqa: E402

M = mavutil.mavlink


class FakePx4(threading.Thread):
    def __init__(self, port):
        super().__init__(daemon=True)
        self.conn = mavutil.mavlink_connection(f'udpout:127.0.0.1:{port}', source_system=1, source_component=1)
        self.store = {M.MAV_MISSION_TYPE_MISSION: [], M.MAV_MISSION_TYPE_FENCE: []}
        self.params = {}            # nombre -> (float en crudo, tipo)
        self.armed = False
        self.reject = None          # MAV_MISSION_RESULT con el que rechaza la carga
        self.corrupt = None         # función que altera la lista guardada (fallo de almacenamiento)
        self.ignore_params = ()     # parámetros que confirma con el valor viejo
        self.drop_every = 0         # pierde uno de cada N mensajes recibidos
        self.silent = False
        self.uploads = 0
        self._received = 0
        self._incoming = None       # (tipo, total, recibidos, destinatario)
        self._last_request = 0.0
        self._run = True

    def stop(self):
        self._run = False
        self.join()
        self.conn.close()

    def plan_id(self, kind):
        return zlib.crc32(repr([(i.command, i.x, i.y, i.z) for i in self.store[kind]]).encode()) if self.store[kind] else 0

    def run(self):
        last = 0.0
        while self._run:
            if not self.silent and time.monotonic() - last > 0.1:
                last = time.monotonic()
                mode = M.MAV_MODE_FLAG_SAFETY_ARMED if self.armed else 0
                self.conn.mav.heartbeat_send(M.MAV_TYPE_QUADROTOR, M.MAV_AUTOPILOT_PX4, mode, 0, 0)
                self._send_mission_current()
            if self._incoming and not self.silent and time.monotonic() - self._last_request > 0.05:
                self._request_next()   # PX4 repite la petición si el elemento no llega
            try:
                msg = self.conn.recv_match(blocking=True, timeout=0.02)
            except ConnectionError:
                continue
            if msg is None or self.silent:
                continue
            self._received += 1
            if self.drop_every and self._received % self.drop_every == 0:
                continue
            handler = getattr(self, 'on_' + msg.get_type().lower(), None)
            if handler:
                handler(msg, msg.get_srcSystem(), msg.get_srcComponent())

    def _send_mission_current(self):
        """A mano, porque pymavlink no conoce mission_id ni fence_id."""
        payload = struct.pack('<HHBBII', 0, 0, 0, 0, self.plan_id(M.MAV_MISSION_TYPE_MISSION),
                              self.plan_id(M.MAV_MISSION_TYPE_FENCE)).rstrip(b'\0') or b'\0'
        mav = self.conn.mav
        head = struct.pack('<BBBBBBBHB', len(payload), 0, 0, mav.seq, 1, 1, 42, 0, 0)[:9]
        crc = mavutil.x25crc(head + payload)
        crc.accumulate(bytes([M.MAVLink_mission_current_message.crc_extra]))
        mav.seq = (mav.seq + 1) % 256
        self.conn.write(b'\xfd' + head + payload + struct.pack('<H', crc.crc))

    def on_mission_count(self, msg, sysid, compid):
        if self.reject is not None:
            self.conn.mav.mission_ack_send(sysid, compid, self.reject, msg.mission_type)
            return
        self._incoming = (msg.mission_type, msg.count, [], (sysid, compid))
        self._request_next()

    def _request_next(self):
        kind, _, items, (sysid, compid) = self._incoming
        self._last_request = time.monotonic()
        self.conn.mav.mission_request_int_send(sysid, compid, len(items), kind)

    def on_mission_item_int(self, msg, sysid, compid):
        if self._incoming is None:
            return
        kind, count, items, _ = self._incoming
        if msg.seq == len(items):
            items.append(msg)
        if len(items) < count:
            self._request_next()
            return
        self.store[kind] = self.corrupt(kind, items) if self.corrupt else items
        self.uploads += 1
        self._incoming = None
        self.conn.mav.mission_ack_send(sysid, compid, M.MAV_MISSION_ACCEPTED, kind)

    def on_mission_request_list(self, msg, sysid, compid):
        self.conn.mav.mission_count_send(sysid, compid, len(self.store[msg.mission_type]), msg.mission_type)

    def on_mission_request_int(self, msg, sysid, compid):
        i = self.store[msg.mission_type][msg.seq]
        frame = {5: 0, 6: 3}.get(i.frame, i.frame)   # como PX4: devuelve el marco sin _INT
        self.conn.mav.mission_item_int_send(sysid, compid, msg.seq, frame, i.command, 0, 1, i.param1, 0, 0, 0,
                                            i.x, i.y, i.z, msg.mission_type)

    def _send_param(self, name):
        raw, kind = self.params[name]
        self.conn.mav.param_value_send(name.encode(), raw, kind, 1, 0)

    def on_param_set(self, msg, *_):
        if msg.param_id not in self.ignore_params:
            self.params[msg.param_id] = (msg.param_value, msg.param_type)
        self._send_param(msg.param_id)

    def on_param_request_read(self, msg, *_):
        if msg.param_id in self.params:
            self._send_param(msg.param_id)
