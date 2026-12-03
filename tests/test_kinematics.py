"""Section 2 kinematics: exact pin geometry, closed-form inverses, IK, workspace limits."""
import math

import numpy as np
import pytest

from laalib.actuator import VARIANTS
from laalib.kinematics import (L1, L2, MOUNT, T1_RANGE, T2_RANGE, Z_S, actuator_gap, allowed_fraction, elbow_angle, elbow_length, ik, invert,
                               moment_arm, points, pose_allowed, shoulder_angle, shoulder_length, t2_min_table)


def test_lengths_within_stroke():
    a, b = VARIANTS[MOUNT.shoulder], VARIANTS[MOUNT.elbow]
    for t in np.linspace(*T1_RANGE, 30):
        assert a.L_retracted < shoulder_length(MOUNT, t) < a.L_extended
    for t in np.linspace(*T2_RANGE, 30):
        assert b.L_retracted < elbow_length(MOUNT, t) < b.L_extended


def test_monotonic_and_moment_arms():
    L = [shoulder_length(MOUNT, t) for t in np.linspace(*T1_RANGE, 50)]
    assert np.all(np.diff(L) > 0)
    E = [elbow_length(MOUNT, t) for t in np.linspace(*T2_RANGE, 50)]
    assert np.all(np.diff(E) < 0)
    assert moment_arm(lambda x: shoulder_length(MOUNT, x), 10.0) > 60         # big lever where gravity torque is largest
    assert abs(moment_arm(lambda x: elbow_length(MOUNT, x), -85.0)) > 30


@pytest.mark.parametrize("t", [10.0, 33.3, 61.0, 95.0])
def test_shoulder_inverse(t):
    L = shoulder_length(MOUNT, t)
    assert shoulder_angle(L) == pytest.approx(t, abs=1e-6)
    assert invert(lambda x: shoulder_length(MOUNT, x), L, *T1_RANGE) == pytest.approx(t, abs=1e-6)


@pytest.mark.parametrize("t", [-140.0, -97.5, -55.0, -30.0])
def test_elbow_inverse(t):
    assert elbow_angle(elbow_length(MOUNT, t)) == pytest.approx(t, abs=1e-6)


def test_ik_roundtrip():
    for t1, t2 in ((45, -80), (70, -40), (60, -120), (20, -35)):
        S, E, W, T = points(t1, t2)
        r = ik(*W)
        assert r is not None and r[0] == pytest.approx(t1, abs=1e-6) and r[1] == pytest.approx(t2, abs=1e-6)


def test_workspace_limits():
    assert pose_allowed(45, -80) and pose_allowed(10, -30)
    assert not pose_allowed(10, -140)               # gripper would hit the base
    assert not pose_allowed(5, -60)                 # joint limit
    assert allowed_fraction() > 0.65
    for t1 in np.linspace(*T1_RANGE, 12):
        for t2 in np.linspace(*T2_RANGE, 12):
            if pose_allowed(t1, t2):
                assert actuator_gap(t1, t2) >= 2.0      # the two actuators never touch


def test_t2_table_is_conservative():
    t1s, tmin = t2_min_table()
    for k, a in enumerate(t1s):
        for t1 in np.linspace(a, min(a + 5, T1_RANGE[1]), 4):
            for t2 in np.linspace(tmin[k], T2_RANGE[1], 9):
                assert pose_allowed(t1, t2), (t1, t2)
