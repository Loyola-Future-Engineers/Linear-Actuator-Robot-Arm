"""Analysis sanity checks and CAD invariants (printability, assembly placement)."""
import numpy as np
import pytest

from laalib import analysis as A
from laalib.assembly import ActuatorAsm, ArmAsm
from laalib.geometry import CQ, mesh_of
from laalib.kinematics import MOUNT, actuator_pins


def test_payload_and_forces():
    assert A.max_payload(10.0, -30.0) > 0.5                      # actuators carry well over the rated payload at full reach
    assert A.RATED_PAYLOAD_KG <= A.gripper_grip()["hold_kg"]
    Fs, Fe = A.actuator_forces(10.0, -30.0, A.RATED_PAYLOAD_KG)
    assert abs(Fs) < A.capacity() and abs(Fe) < A.capacity()
    assert A.actuator_forces(45, -80, 0.2)[0] > A.actuator_forces(45, -80, 0.0)[0]


def test_stability():
    sf, _ = A.stability(10.0, -30.0, A.RATED_PAYLOAD_KG)
    assert sf > 2.0


def test_power_budget_within_supply():
    pw = A.power_budget()
    assert max(pw.values()) < 5.0                                 # 12 V 5 A supply


@pytest.mark.parametrize("b,kw", [("act_housing", dict(stroke=50.0)), ("act_housing", dict(stroke=120.0)), ("act_nut_carrier", {}),
                                  ("upper_arm_plate", dict(side=1)), ("forearm_plate", dict(side=-1)), ("base_plate", {}), ("tower_plate", dict(side=1))])
def test_parts_printable(b, kw):
    m = mesh_of(CQ(b, **kw))
    assert m.is_watertight and max(m.extents) <= 250.0


def test_actuator_pins_coincide_with_arm():
    """Actuator rod-end pin lands exactly on the arm pin computed by the kinematics."""
    a = ArmAsm(45.0, -80.0)
    G1, P1, G2, P2 = actuator_pins(45.0, -80.0)
    for nm, pt in (("pin_P1", P1), ("pin_P2", P2), ("pin_G1", G1), ("pin_G2", G2)):
        p = next(q for q in a.parts if q.name == nm)
        assert p.T[[0, 2], 3] == pytest.approx(pt, abs=1e-6)
    from laalib.actuator import VARIANTS
    assert 0 < a.ext[0] < VARIANTS["LA-80"].stroke and 0 < a.ext[1] < VARIANTS["LA-80"].stroke


def test_actuator_extension_moves_rod():
    lo = next(p for p in ActuatorAsm("LA-80", 0.0).parts if p.name == "rod_end").T[0, 3]
    hi = next(p for p in ActuatorAsm("LA-80", 1.0).parts if p.name == "rod_end").T[0, 3]
    assert hi - lo == pytest.approx(80.0)
