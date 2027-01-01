"""Tests de la traducción y la comparación del plan (sin MAVLink)."""
from dataclasses import replace

import pytest

from drone_fcu_loader import plan as P

SQUARE = [(43.60, 1.44), (43.61, 1.44), (43.61, 1.45), (43.60, 1.45)]


def make_plan(**kw):
    base = dict(plan_hash=7, fences=[(True, SQUARE), (False, SQUARE[:3])],
                mission=[(22, 43.6, 1.44, 40.0), (16, 43.605, 1.445, 22.5), (20, 0.0, 0.0, 0.0)],
                params={'GF_ACTION': 3, 'DG_RADIUS': 10.0})
    base.update(kw)
    return P.FcuPlan(**base)


def test_fence_items_carry_vertex_count_and_type():
    items = make_plan().fence_items()
    assert [i.command for i in items] == [5001] * 4 + [5002] * 3
    assert [i.param1 for i in items] == [4.0] * 4 + [3.0] * 3
    assert (items[0].lat_e7, items[0].lon_e7) == (436000000, 14400000)


def test_rtl_uses_the_mission_frame():
    items = make_plan().mission_items()
    assert items[-1].frame == P.FRAME_MISSION
    assert items[0].frame == P.FRAME_GLOBAL_RELATIVE_ALT_INT


def test_complete_plan_has_no_problems():
    assert make_plan().problems() == []


@pytest.mark.parametrize('change, text', [
    ({'fences': [(False, SQUARE)]}, 'volumen operacional'),
    ({'fences': [(True, SQUARE[:2])]}, 'menos de 3'),
    ({'mission': []}, 'sin misión'),
    ({'params': {}}, 'sin parámetros'),
])
def test_incomplete_plan_is_reported(change, text):
    assert any(text in p for p in make_plan(**change).problems())


def test_readback_within_px4_rounding_matches():
    sent = make_plan().mission_items()
    read = [replace(i, frame=3, lat_e7=i.lat_e7 - 1) for i in sent[:-1]] + [replace(sent[-1], frame=2)]
    assert P.compare_items('misión', sent, read) == []


@pytest.mark.parametrize('change', [
    {'lat_e7': 436000100}, {'lon_e7': 0}, {'command': 5002}, {'param1': 3.0}, {'frame': 3},
])
def test_any_fence_difference_is_detected(change):
    sent = make_plan().fence_items()
    assert P.compare_items('geovalla', sent, [replace(sent[0], **change)] + sent[1:])


def test_altitude_difference_and_nan_are_detected():
    sent = make_plan().mission_items()
    for alt in (41.0, float('nan')):
        assert P.compare_items('misión', sent, [replace(sent[0], alt_m=alt)] + sent[1:])


def test_missing_item_is_detected():
    sent = make_plan().fence_items()
    assert P.compare_items('geovalla', sent, sent[:-1])


def test_param_match_requires_same_type_and_value():
    assert P.param_matches(3, 3) and not P.param_matches(3, 2)
    assert P.param_matches(10.1, 10.100000381469727)   # float32
    assert not P.param_matches(10.0, 10.01)
    assert not P.param_matches(3, 3.0)
