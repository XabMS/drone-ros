"""Tests de la carga contra un PX4 simulado por UDP local."""
import socket
import struct

import pytest

pytest.importorskip('pymavlink')

from fake_px4 import M, FakePx4  # noqa: E402

from drone_fcu_loader import loader as L  # noqa: E402
from drone_fcu_loader.fcu_link import FcuLink, plan_ids  # noqa: E402
from test_plan import make_plan  # noqa: E402

FENCE, MISSION = M.MAV_MISSION_TYPE_FENCE, M.MAV_MISSION_TYPE_MISSION


@pytest.fixture
def rig(monkeypatch):
    monkeypatch.setattr('drone_fcu_loader.fcu_link.REPLY_TIMEOUT_S', 0.15)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(('127.0.0.1', 0))
        port = s.getsockname()[1]
    link = FcuLink(f'udpin:127.0.0.1:{port}')
    px4 = FakePx4(port)
    px4.start()
    link.poll(0.4)
    loader = L.Loader(link)
    loader.set_plan(make_plan())
    yield px4, loader
    px4.stop()
    link.close()


def test_load_is_verified_and_stored(rig):
    px4, loader = rig
    status = loader.load()
    assert (status.state, status.plan_hash) == (L.VERIFIED, 7), status.message
    assert len(px4.store[FENCE]) == 7 and len(px4.store[MISSION]) == 3
    assert struct.unpack('<i', struct.pack('<f', px4.params['GF_ACTION'][0]))[0] == 3
    loader.link.poll(0.3)
    assert loader.watch().state == L.VERIFIED
    assert loader.recheck_params().state == L.VERIFIED


def test_load_survives_lost_messages(rig):
    px4, loader = rig
    px4.drop_every = 6
    assert loader.load().state == L.VERIFIED, loader.status.message


def test_nothing_is_sent_while_armed(rig):
    px4, loader = rig
    px4.armed = True
    loader.link.poll(0.3)
    status = loader.load()
    assert status.state == L.IDLE and 'armada' in status.message
    assert px4.uploads == 0 and not px4.params


def test_nothing_is_sent_without_px4(rig):
    px4, loader = rig
    loader.link.heartbeat_s = 0.0
    px4.silent = True
    assert loader.load().state == L.IDLE
    assert px4.uploads == 0


def test_incomplete_plan_is_not_sent(rig):
    px4, loader = rig
    loader.set_plan(make_plan(fences=[]))
    assert loader.load().state == L.FAILED
    assert px4.uploads == 0 and not px4.params


def test_rejection_by_px4_fails(rig):
    px4, loader = rig
    px4.reject = M.MAV_MISSION_NO_SPACE
    status = loader.load()
    assert status.state == L.FAILED and 'NO_SPACE' in status.message


def test_accepted_but_badly_stored_fence_fails(rig):
    px4, loader = rig

    def shift(kind, items):
        if kind == FENCE:
            items[2].x += 1000
        return items
    px4.corrupt = shift
    status = loader.load()
    assert status.state == L.FAILED and 'geovalla 2' in status.message


def test_parameter_that_does_not_change_fails(rig):
    px4, loader = rig
    zero_int = struct.unpack('<f', struct.pack('<i', 0))[0]
    px4.params['GF_ACTION'] = (zero_int, M.MAV_PARAM_TYPE_INT32)
    px4.ignore_params = ('GF_ACTION',)
    status = loader.load()
    assert status.state == L.FAILED and 'GF_ACTION' in status.message


def test_px4_silent_halfway_fails(rig):
    px4, loader = rig
    px4.silent = True
    assert loader.load().state == L.FAILED


@pytest.mark.parametrize('kind, word', [(FENCE, 'geovalla'), (MISSION, 'misión')])
def test_change_by_another_station_is_detected_even_armed(rig, kind, word):
    px4, loader = rig
    assert loader.load().state == L.VERIFIED
    px4.armed = True
    px4.store[kind] = px4.store[kind][:-1]
    loader.link.poll(0.4)
    status = loader.watch()
    assert status.state == L.MODIFIED and word in status.message


def test_changed_parameter_is_detected(rig):
    px4, loader = rig
    assert loader.load().state == L.VERIFIED
    px4.params['DG_RADIUS'] = (99.0, M.MAV_PARAM_TYPE_REAL32)
    assert loader.recheck_params().state == L.MODIFIED


def test_lost_px4_invalidates_the_verification(rig):
    _, loader = rig
    assert loader.load().state == L.VERIFIED
    loader.link.heartbeat_s -= 10.0
    assert loader.watch().state == L.IDLE


def test_new_plan_discards_the_previous_verification(rig):
    _, loader = rig
    assert loader.load().state == L.VERIFIED
    loader.set_plan(make_plan(plan_hash=8))
    assert (loader.status.state, loader.status.plan_hash) == (L.IDLE, 8)


def test_plan_ids_are_read_from_truncated_frames():
    payload = struct.pack('<HHBBII', 1, 4, 0, 0, 0x01020304, 0)
    full = b'\xfd' + bytes([len(payload)]) + bytes(8) + payload
    cut = payload.rstrip(b'\0')
    assert plan_ids(full + b'crc') == (0x01020304, 0)
    assert plan_ids(b'\xfd' + bytes([len(cut)]) + bytes(8) + cut + b'\xff\xff') == (0x01020304, 0)
