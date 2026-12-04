"""Section 2 kinematics: arm plane (x forward, z up) after the base rotation.

  S  shoulder pivot (0, Z_S)        theta1 = upper-arm angle from horizontal
  E  elbow = S + L1 (cos t1, sin t1)  theta2 = forearm angle relative to the upper arm (negative = folding down)
  W  wrist = E + L2 (cos(t1 + t2), sin(t1 + t2)); the gripper (L3) points along the forearm; the wrist servo rolls it

Shoulder actuator: ground pivot G1 (on the base tower, fixed) to pin P1 on the upper arm (local coords a1, b1).
Elbow actuator: pin G2 on the upper arm (local a2, b2) to a lever pin P2 on the forearm (local -c, d: behind the elbow).
Joint angle <-> actuator length are exact (law of cosines), so the steppers' positions give true joint angles.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .actuator import VARIANTS

Z_S = 118.0            # shoulder pivot height above the base plate
L1, L2, L3 = 200.0, 170.0, 100.0     # L3: wrist point (forearm end) to the finger-pad centre
T1_RANGE = (10.0, 95.0)        # deg
T2_RANGE = (-140.0, -30.0)     # deg (relative)


def rot(v, a):
    c, s = math.cos(a), math.sin(a)
    return np.array([c * v[0] - s * v[1], s * v[0] + c * v[1]])


def points(t1, t2):
    a1, a12 = math.radians(t1), math.radians(t1 + t2)
    S = np.array([0.0, Z_S])
    E = S + L1 * np.array([math.cos(a1), math.sin(a1)])
    W = E + L2 * np.array([math.cos(a12), math.sin(a12)])
    T = W + L3 * np.array([math.cos(a12), math.sin(a12)])   # gripper along the forearm (wrist = roll)
    return S, E, W, T


@dataclass(frozen=True)
class Mount:
    G1: tuple = (18.0, 44.0)        # shoulder actuator ground pivot (x, z) on the tower   (from synthesize_shoulder)
    P1: tuple = (192.0, -30.0)      # on the upper arm (along, perpendicular) - local       (from synthesize_shoulder)
    G2: tuple = (-26.0, 38.0)       # elbow actuator rear pin on the upper arm (local)     (from synthesize_elbow)
    P2: tuple = (-44.0, 6.0)        # elbow lever pin on the forearm (local, behind the elbow)
    shoulder: str = "LA-80"
    elbow: str = "LA-80"


def p1_world(m: Mount, t1):
    S = np.array([0.0, Z_S])
    return S + rot(np.array(m.P1), math.radians(t1))


def shoulder_length(m: Mount, t1):
    return float(np.linalg.norm(p1_world(m, t1) - np.array(m.G1)))


def elbow_length(m: Mount, t2):
    """Elbow actuator length depends only on the relative angle t2 (both pins ride on the arm links)."""
    G2 = np.array(m.G2)                                     # upper-arm frame, elbow at (L1, 0)
    P2 = np.array([L1, 0.0]) + rot(np.array(m.P2), math.radians(t2))
    return float(np.linalg.norm(P2 - G2))


def moment_arm(lfun, ang, d=0.05):
    """dL/dtheta (mm per rad) = moment arm of the actuator about its joint."""
    return (lfun(ang + d) - lfun(ang - d)) / math.radians(2 * d)


def invert(lfun, L, lo, hi):
    """Joint angle for an actuator length (monotonic range)."""
    flo = lfun(lo) - L
    for _ in range(60):
        mid = (lo + hi) / 2
        fm = lfun(mid) - L
        if (fm > 0) == (flo > 0):
            lo, flo = mid, fm
        else:
            hi = mid
    return (lo + hi) / 2


def synthesize_shoulder(variant="LA-80"):
    act = VARIANTS[variant]
    best = None
    t = np.linspace(*T1_RANGE, 41)
    for gx in np.arange(-150.0, 30.0, 6.0):
        for gz in np.arange(20.0, Z_S - 10.0, 6.0):
            for a in np.arange(60.0, 195.0, 6.0):
                for b in (-26.0, -20.0, -14.0):
                    m = Mount(G1=(gx, gz), P1=(a, b))
                    L = np.array([shoulder_length(m, x) for x in t])
                    if L.min() < act.L_retracted + 1 or L.max() > act.L_extended - 1:
                        continue
                    r = np.abs(np.gradient(L, np.radians(t)))
                    if np.any(np.diff(L) <= 0) and np.any(np.diff(L) >= 0):
                        continue                       # not monotonic
                    if r.min() < 15.0:
                        continue
                    score = -np.max(np.cos(np.radians(t)) / r)   # minimise the worst gravity-load force (torque ~ cos t1)
                    if best is None or score > best[0]:
                        best = (score, m)
    return best


def synthesize_elbow(m: Mount, variant="LA-80"):
    act = VARIANTS[variant]
    best = None
    t = np.linspace(*T2_RANGE, 41)
    for gx in np.arange(-60.0, 120.0, 5.0):
        for gz in (16.0, 22.0, 28.0, 34.0):
            for c in np.arange(18.0, 56.0, 3.0):
                for d in (-12.0, -6.0, 0.0, 6.0, 12.0, 18.0):
                    mm = Mount(G1=m.G1, P1=m.P1, G2=(gx, gz), P2=(-c, d), shoulder=m.shoulder, elbow=variant)
                    L = np.array([elbow_length(mm, x) for x in t])
                    if L.min() < act.L_retracted + 1 or L.max() > act.L_extended - 1:
                        continue
                    if np.any(np.diff(L) <= 0) and np.any(np.diff(L) >= 0):
                        continue
                    r = np.abs(np.gradient(L, np.radians(t)))
                    if r.min() < 12.0:
                        continue
                    score = -np.max(1.0 / r)
                    if best is None or score > best[0]:
                        best = (score, mm)
    return best


MOUNT = Mount()
TIP_Z_MIN = 35.0            # gripper tip / wrist above the base plate + turntable (mm)
NEAR_R, NEAR_Z = 110.0, 150.0  # inside the tower / turntable radius the tool must stay above NEAR_Z
CLEAR_MARGIN = 2.0          # required gap between the two actuators (mm)


def actuator_outline(rear, front, L_retr_body):
    """2-D outline (arm plane) of an actuator between its pins: rear clevis (half-width 8), motor + housing + cap
    (half-width 22, flanges), tube + rod end (half-width 9).  Both actuators lie in the mid-plane y = 0 and their
    cross-sections are aligned with y, so a 2-D overlap test in the x-z plane is exact for the outlines."""
    from shapely.geometry import Polygon
    from .actuator import L_CAP, L_MOTOR, L_PLATE, X_CLEVIS
    rear, front = np.asarray(rear, float), np.asarray(front, float)
    d = front - rear
    L = float(np.linalg.norm(d))
    u = d / L
    n = np.array([-u[1], u[0]])
    x_body1 = L_retr_body                       # rear pin -> front face of the cap
    segs = [(-8.0, X_CLEVIS - 4.0, 8.0), (X_CLEVIS - 4.0, x_body1, 22.0), (x_body1, L + 8.0, 9.0)]
    polys = []
    for x0, x1, h in segs:
        pts = [rear + u * x0 + n * h, rear + u * x1 + n * h, rear + u * x1 - n * h, rear + u * x0 - n * h]
        polys.append(Polygon(pts))
    from shapely.ops import unary_union
    return unary_union(polys)


def actuator_pins(t1, t2, m: Mount = None):
    """World (arm-plane) pin positions: shoulder (G1, P1), elbow (G2, P2)."""
    m = m or MOUNT
    S = np.array([0.0, Z_S])
    G1 = np.array(m.G1)
    P1 = S + rot(np.array(m.P1), math.radians(t1))
    G2 = S + rot(np.array(m.G2), math.radians(t1))
    E = S + rot(np.array([L1, 0.0]), math.radians(t1))
    P2 = E + rot(np.array(m.P2), math.radians(t1 + t2))
    return G1, P1, G2, P2


def actuator_gap(t1, t2, m: Mount = None):
    """Minimum gap (mm) between the shoulder and elbow actuator outlines and from either to the turntable (z < 20)."""
    from shapely.geometry import box as sbox
    from .actuator import HOUSING_SPARE, L_CAP, L_CARRIER, L_MOTOR, L_PLATE, X_CLEVIS
    m = m or MOUNT
    G1, P1, G2, P2 = actuator_pins(t1, t2, m)
    out = []
    for (r, f, var) in ((G1, P1, m.shoulder), (G2, P2, m.elbow)):
        body = X_CLEVIS + L_MOTOR + L_PLATE + VARIANTS[var].L_housing + L_CAP
        out.append(actuator_outline(r, f, body))
    floor = sbox(-200, -50, 200, 20.0)
    return min(out[0].distance(out[1]), out[0].distance(floor), out[1].distance(floor))


def pose_allowed(t1, t2, m: Mount = None):
    """Joint limits + coupled workspace limits:
      * wrist and gripper tip above TIP_Z_MIN, and above NEAR_Z when within NEAR_R of the base axis;
      * the two actuators (same mid-plane) never closer than CLEAR_MARGIN, and clear of the turntable."""
    if not (T1_RANGE[0] <= t1 <= T1_RANGE[1] and T2_RANGE[0] <= t2 <= T2_RANGE[1]):
        return False
    S, E, W, T = points(t1, t2)
    for p in (W, T):
        if p[1] < TIP_Z_MIN or (abs(p[0]) < NEAR_R and p[1] < NEAR_Z):
            return False
    return actuator_gap(t1, t2, m) >= CLEAR_MARGIN


def allowed_fraction(m: Mount = None, n1=18, n2=23):
    g = [(a, b) for a in np.linspace(*T1_RANGE, n1) for b in np.linspace(*T2_RANGE, n2)]
    return sum(pose_allowed(a, b, m) for a, b in g) / len(g)
def ik(wx, wz):
    """Inverse kinematics in the arm plane for the WRIST point (wx, wz).  Returns (t1, t2) in deg (elbow-up), or
    None if unreachable or outside the joint / workspace limits."""
    dx, dz = wx, wz - Z_S
    r2 = dx * dx + dz * dz
    c2 = (r2 - L1 ** 2 - L2 ** 2) / (2 * L1 * L2)
    if abs(c2) > 1:
        return None
    t2 = -math.degrees(math.acos(c2))
    t1 = math.degrees(math.atan2(dz, dx) - math.atan2(L2 * math.sin(math.radians(t2)), L1 + L2 * math.cos(math.radians(t2))))
    if not pose_allowed(t1, t2):
        return None
    return t1, t2


# ------------------------------------------------------------------ closed-form inverse (mirrored in firmware/arm_controller/arm_math.h)
def _inv_closed(D, P, L, lo, hi):
    """Angle t with |D + R(t) P| = L:  L^2 = |D|^2 + |P|^2 + 2 |D||P| cos(t + phiP - phiD).  Picks the root in [lo, hi]."""
    d, p = math.hypot(*D), math.hypot(*P)
    c = (L * L - d * d - p * p) / (2 * d * p)
    if abs(c) > 1:
        return None
    base = math.atan2(D[1], D[0]) - math.atan2(P[1], P[0])
    for sgn in (1, -1):
        t = math.degrees(base + sgn * math.acos(c))
        t = (t + 180) % 360 - 180
        if lo - 1e-6 <= t <= hi + 1e-6:
            return t
    return None


def shoulder_angle(L, m: Mount = None):
    m = m or MOUNT
    D = (0.0 - m.G1[0], Z_S - m.G1[1])
    return _inv_closed(D, m.P1, L, T1_RANGE[0] - 15, T1_RANGE[1] + 15)


def elbow_angle(L, m: Mount = None):
    m = m or MOUNT
    D = (L1 - m.G2[0], 0.0 - m.G2[1])
    return _inv_closed(D, m.P2, L, T2_RANGE[0] - 15, T2_RANGE[1] + 15)


T2MIN_STEP = 5.0


def t2_min_table(step=T2MIN_STEP, n2=221):
    """Firmware workspace table: for each t1 band [k*step, (k+1)*step] the smallest t2 that is allowed for EVERY t1 in
    the band (checked on a fine grid), so the firmware's piecewise-constant limit is conservative."""
    t1s = np.arange(T1_RANGE[0], T1_RANGE[1], step)
    t2s = np.linspace(*T2_RANGE, n2)
    out = []
    for a in t1s:
        band = np.linspace(a, min(a + step, T1_RANGE[1]), 6)
        ok = [all(pose_allowed(x, b) for x in band) for b in t2s]
        # smallest t2 such that every t2 above it (to T2 max) is allowed
        tmin = T2_RANGE[1] + 1
        for b, good in zip(t2s[::-1], ok[::-1]):
            if not good:
                break
            tmin = b
        out.append(round(float(tmin), 1))
    return [float(x) for x in t1s], out
