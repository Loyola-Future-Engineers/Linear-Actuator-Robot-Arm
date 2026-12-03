"""Section 1: actuator geometry and analytical performance."""
import math

import pytest

from laalib.actuator import G, SCREWS, SELECTED, VARIANTS, Actuator


def test_variant_lengths():
    for v, a in VARIANTS.items():
        assert a.L_extended - a.L_retracted == pytest.approx(a.stroke)
        assert a.L_housing == pytest.approx(a.stroke + 24.0 + 10.0)
    assert VARIANTS["LA-80"].L_retracted == pytest.approx(189.0)


def test_screw_efficiency_and_locking():
    eff = [s.efficiency for s in SCREWS.values()]
    assert eff == sorted(eff)                       # longer lead -> more efficient
    assert SELECTED.self_locking                    # arm holds pose with the drivers disabled
    assert not SCREWS["T8 x 8 (4-start)"].self_locking
    lam = math.atan(2.0 / (math.pi * 7.0))
    phi = math.atan(0.2 / math.cos(math.radians(15)))
    assert SELECTED.efficiency == pytest.approx(math.tan(lam) / math.tan(lam + phi))


def test_force_speed_tradeoff():
    a = Actuator(80.0)
    assert a.speed(200) == pytest.approx(200 / 60 * 2.0)
    assert a.force(100) > a.force(400)              # torque falls with speed
    assert a.mech_advantage == pytest.approx(2 * math.pi * SELECTED.efficiency / 0.002)
    assert a.torque_for(a.force(100)) == pytest.approx(a.motor.torque_at(100) / a.sf)


def test_buckling_not_governing():
    for a in VARIANTS.values():
        b = a.buckling()
        assert b["governing_N"] / 4 > a.force(200)  # buckling margin > 4 at the motor-limited force


def test_safe_load_bounds():
    a = VARIANTS["LA-80"]
    assert 50 < a.safe_load(200) <= 250
