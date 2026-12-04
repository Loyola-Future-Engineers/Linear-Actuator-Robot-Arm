"""Arm statics, payload, stability and power (ANALYTICAL; masses estimated, component data typical / ASSUMED).

Conventions: arm plane after base rotation; angles in deg; forces N; lengths mm unless noted.  Everything here is a
calculation - nothing has been measured."""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .actuator import G, MOTOR, SCREWS, VARIANTS, Actuator
from .kinematics import (L1, L2, L3, MOUNT, T1_RANGE, T2_RANGE, Z_S, elbow_length, moment_arm, points, pose_allowed, rot, shoulder_length)

RPM_OP = 200.0          # operating screw speed (rpm): 6.7 mm/s = 1333 half-steps/s per actuator
MICROSTEP = 2              # half-step (A4988 MS1 jumper only): 200 steps/mm, total step rate ~3 kHz on the Uno
RING_TEETH, PULLEY_TEETH = 267, 20     # GT2 belt glued round the 170 mm turntable rim, 20 T motor pulley


@dataclass(frozen=True)
class Masses:
    """kg (ESTIMATES: printed parts from CAD volume x infill, purchased parts from typical data sheets)."""
    upper: float = 0.17         # 2 upper-arm plates + stub pins + bearings
    fore: float = 0.11          # 2 forearm plates + wrist bracket + elbow stubs
    wrist_servo: float = 0.014
    gripper: float = 0.085      # palm, fingers, MG996R gripper servo (55 g)
    actuator: float = 0.36      # NEMA17-34 with screw (0.24) + housing / plate / cap / carrier / tube / clevises
    base: float = 1.95          # base plate + tray + electronics + base motor + lazy susan + turntable + towers + 0.5 kg steel ballast
    upper_cg: float = 0.45      # along L1
    fore_cg: float = 0.40       # along L2


M = Masses()


def _actuator_points(t1, t2):
    S = np.array([0.0, Z_S])
    G1 = np.array(MOUNT.G1)
    P1 = S + rot(np.array(MOUNT.P1), math.radians(t1))
    G2 = S + rot(np.array(MOUNT.G2), math.radians(t1))
    E = S + rot(np.array([L1, 0.0]), math.radians(t1))
    P2 = E + rot(np.array(MOUNT.P2), math.radians(t1 + t2))
    return G1, P1, G2, P2


def joint_torques(t1, t2, payload_kg=0.0):
    """Gravity torques (N m) the shoulder and elbow actuators must resist (positive = holding the arm up)."""
    S, E, W, T = points(t1, t2)
    G1, P1, G2, P2 = _actuator_points(t1, t2)
    a12 = math.radians(t1 + t2)
    fore_cg = E + M.fore_cg * L2 * np.array([math.cos(a12), math.sin(a12)])
    grip_cg = W + 0.45 * L3 * np.array([math.cos(a12), math.sin(a12)])
    el_cg = (G2 + P2) / 2
    upper_cg = S + M.upper_cg * (E - S)
    # elbow: forearm + wrist servo + gripper + payload + half the elbow actuator (at P2)
    Te = G * (M.fore * (fore_cg[0] - E[0]) + M.wrist_servo * (W[0] - E[0]) + (M.gripper + payload_kg) * (grip_cg[0] - E[0])
              + 0.5 * M.actuator * (P2[0] - E[0])) / 1000
    # shoulder: everything beyond the shoulder pivot (the shoulder actuator: half at P1)
    Ts = G * (M.upper * (upper_cg[0] - S[0]) + M.fore * (fore_cg[0] - S[0]) + M.wrist_servo * (W[0] - S[0])
              + (M.gripper + payload_kg) * (grip_cg[0] - S[0]) + M.actuator * (el_cg[0] - S[0]) + 0.5 * M.actuator * (P1[0] - S[0])) / 1000
    return Ts, Te


def actuator_forces(t1, t2, payload_kg=0.0):
    """Axial force (N) in the shoulder and elbow actuators.  Positive = the actuator pushes (extending raises the arm)."""
    Ts, Te = joint_torques(t1, t2, payload_kg)
    rs = moment_arm(lambda a: shoulder_length(MOUNT, a), t1) / 1000          # m (dL/dtheta: >0 -> extension raises)
    re = moment_arm(lambda a: elbow_length(MOUNT, a), t2) / 1000
    return Ts / rs, Te / re          # virtual work: tau = F * dL/dtheta  (negative force = the actuator pulls)


def capacity(variant="LA-80", rpm=RPM_OP):
    return Actuator(VARIANTS[variant].stroke, microstep=MICROSTEP).safe_load(rpm)


def max_payload(t1, t2, rpm=RPM_OP):
    """Largest payload (kg) for which both actuators stay within their safe load (includes the arm self-weight)."""
    Fcap = capacity(MOUNT.shoulder, rpm), capacity(MOUNT.elbow, rpm)
    F0 = actuator_forces(t1, t2, 0.0)
    F1 = actuator_forces(t1, t2, 0.1)
    best = math.inf
    for k in range(2):
        dF = (F1[k] - F0[k]) / 0.1
        if abs(dF) < 1e-9:
            continue
        lim = (math.copysign(Fcap[k], dF) - F0[k]) / dF
        best = min(best, lim)
        if abs(F0[k]) > Fcap[k]:
            return 0.0
    return max(0.0, best)


def payload_map(n1=35, n2=45):
    t1 = np.linspace(*T1_RANGE, n1)
    t2 = np.linspace(*T2_RANGE, n2)
    out = []
    for a in t1:
        for b in t2:
            if pose_allowed(a, b):
                S, E, W, T = points(a, b)
                out.append((a, b, W[0], W[1], T[0], T[1], max_payload(a, b)))
    return np.array(out)


def extension_vs_payload(z_wrist=Z_S):
    """Max payload vs horizontal wrist reach at a fixed wrist height (elbow-up IK)."""
    from .kinematics import ik
    rows = []
    for r in np.arange(80.0, L1 + L2 + 1, 5.0):
        s = ik(r, z_wrist)
        if s is None:
            continue
        rows.append((r, s[0], s[1], max_payload(*s)))
    return np.array(rows)


def force_vs_angle(payloads=(0.0, 0.1, 0.2)):
    """Shoulder force vs t1 with the forearm horizontal (worst for the shoulder); elbow force vs t2 at t1 = 50."""
    sh, el = {}, {}
    for p in payloads:
        sh[p] = np.array([(a, actuator_forces(a, -a, p)[0]) for a in np.linspace(*T1_RANGE, 60) if T2_RANGE[0] <= -a <= T2_RANGE[1]])
        el[p] = np.array([(b, actuator_forces(50.0, b, p)[1]) for b in np.linspace(*T2_RANGE, 60)])
    return sh, el


def lead_comparison(rpm=RPM_OP):
    rows = []
    for k, s in SCREWS.items():
        a = Actuator(80.0, screw=s, microstep=MICROSTEP)
        rows.append(dict(screw=k, lead=s.lead, speed=a.speed(rpm), force=a.force(rpm), eff=s.efficiency, self_locking=s.self_locking,
                         resolution_um=s.lead / (200 * MICROSTEP) * 1000))
    return rows


def force_speed_curve(variant="LA-80"):
    a = Actuator(VARIANTS[variant].stroke, microstep=MICROSTEP)
    rpm = np.linspace(30, 600, 60)
    return rpm, np.array([a.speed(r) for r in rpm]), np.array([a.force(r) for r in rpm]), np.array([MOTOR.torque_at(r) for r in rpm])


# ------------------------------------------------------------------ base stability
BASE_HALF = 120.0          # tipping edge distance from the base axis (flat side; diagonal is 170)
CLAMP_N = 0.0              # unclamped case (the base has clamp slots; clamped = no tipping limit)


def stability(t1, t2, payload_kg=0.0, yaw_to_edge=True):
    """Tipping safety factor about the nearest base edge (flat side, worst case) for the arm pointing at that edge:
    restoring moment of everything behind the edge / overturning moment of everything beyond it."""
    S, E, W, T = points(t1, t2)
    G1, P1, G2, P2 = _actuator_points(t1, t2)
    a12 = math.radians(t1 + t2)
    items = [(M.base, 0.0), (M.upper, (S + M.upper_cg * (E - S))[0]), (M.fore, (E + M.fore_cg * L2 * np.array([math.cos(a12), math.sin(a12)]))[0]),
             (M.wrist_servo, W[0]), (M.gripper + payload_kg, (W + 0.45 * L3 * np.array([math.cos(a12), math.sin(a12)]))[0]),
             (M.actuator, ((G1 + P1) / 2)[0]), (M.actuator, ((G2 + P2) / 2)[0])]
    restore = sum(m * (BASE_HALF - x) for m, x in items if x < BASE_HALF)
    over = sum(m * (x - BASE_HALF) for m, x in items if x > BASE_HALF)
    x_cg = sum(m * x for m, x in items) / sum(m for m, _ in items)
    return (restore / over if over > 0 else math.inf), x_cg


def stability_vs_reach(payloads=(0.0, 0.2, 0.5)):
    from .kinematics import ik
    out = {}
    for p in payloads:
        rows = []
        for r in np.arange(80.0, L1 + L2 + 1, 5.0):
            s = ik(r, 80.0)
            if s is None:
                continue
            sf, xcg = stability(*s, payload_kg=p)
            rows.append((r + L3, min(sf, 50.0), xcg))
        out[p] = np.array(rows)
    return out


# ------------------------------------------------------------------ power
def power_budget():
    """Supply current (A at 12 V) by state.  Stepper draw from copper loss (A4988 chopper); servos typical MG90S."""
    a = Actuator(80.0)
    I_move, I_hold = a.current(), a.current(True)
    logic = 0.10                                  # Uno + CNC shield logic (5 V via the Uno regulator from 12 V, ASSUMED)
    # servo currents at 5 V (typical data): MG90S wrist idle / moving / stall 0.02 / 0.25 / 0.7 A, MG996R gripper
    # 0.01 / 0.5 / 2.5 A; holding an object the MG996R draws ~0.8 A (partial stall at the grip angle)
    idle5, move5, grip5, stall5 = 0.03, 0.75, 0.02 + 0.8, 0.7 + 2.5
    k5 = 5 / 12 / 0.85                            # 5 A buck, 85 % efficient
    states = {
        "idle (actuators disabled, self-locking)": logic + I_hold * 1 + idle5 * k5,          # base motor holds
        "holding a pose (all motors energised)": logic + 3 * I_hold + idle5 * k5,
        "holding a pose with an object gripped": logic + 3 * I_hold + grip5 * k5,
        "coordinated move (3 steppers + servos)": logic + 3 * I_move + move5 * k5,
        "worst case (3 steppers + both servos stalled)": logic + 3 * I_move + stall5 * k5,
    }
    return {k: round(v, 2) for k, v in states.items()}


def base_drive():
    ratio = RING_TEETH / PULLEY_TEETH
    T_motor = 0.40 * 0.8                          # NEMA17-40 holding 0.40 N m (ASSUMED) x 0.8 at low speed
    inertia = (M.upper * 0.10 ** 2 + M.fore * 0.25 ** 2 + (M.gripper + 0.2) * 0.37 ** 2 + 2 * M.actuator * 0.08 ** 2 + 0.25 * 0.085 ** 2 / 2)
    return dict(ratio=round(ratio, 2), steps_per_deg=round(200 * MICROSTEP * ratio / 360, 2), max_speed_deg_s=30.0,
                output_torque_Nm=round(T_motor * ratio * 0.85, 2), arm_inertia_kgm2=round(inertia, 4),
                max_accel_deg_s2=round(math.degrees(T_motor * ratio * 0.85 / 2 / inertia), 0))


GRIP_SERVO = dict(name="MG996R", T_usable=0.40, r_pad=0.046)   # N m usable at 5 V (ASSUMED ~45 % of ~0.9 N m stall), pad radius (m)


def gripper_grip():
    """Holding capacity of the geared two-finger gripper: one MG996R drives both fingers through a 1:1 gear pair,
    friction grip with TPU pads (mu 0.5 ASSUMED), two contacts, pad centre 46 mm from the finger pivot."""
    T, r, mu = GRIP_SERVO["T_usable"], GRIP_SERVO["r_pad"], 0.5
    squeeze = T / (2 * r)              # servo torque shared by the two fingers (gear pair)
    hold_N = 2 * mu * squeeze          # two friction contacts
    return dict(servo=GRIP_SERVO["name"], squeeze_per_finger_N=round(squeeze, 2), friction_hold_N=round(hold_N, 2), hold_kg=round(hold_N / G, 3))


RATED_PAYLOAD_KG = 0.30      # gripper friction hold ~0.45 kg -> SF 1.5; tipping SF >= 2 at full reach; actuators allow > 0.7 kg


def summary():
    pm = payload_map(18, 23)
    a = Actuator(VARIANTS[MOUNT.shoulder].stroke, microstep=MICROSTEP)
    w = pm[:, 6]
    S, E, W, T = points(10.0, -10.0)
    return dict(rpm=RPM_OP, actuator_speed_mm_s=round(a.speed(RPM_OP), 2), actuator_force_N=round(a.force(RPM_OP), 1),
                actuator_safe_load_N=round(a.safe_load(RPM_OP), 1), payload_min_kg=round(float(w.min()), 3),
                payload_median_kg=round(float(np.median(w)), 3), payload_at_full_reach_kg=round(max_payload(10.0, -30.0), 3),
                max_reach_mm=round(float(max(np.hypot(pm[:, 4], 0))), 0), shoulder_deg_s_at_10=round(math.degrees(a.speed(RPM_OP) / moment_arm(
                    lambda x: shoulder_length(MOUNT, x), 10.0)), 2),
                shoulder_deg_s_at_95=round(math.degrees(a.speed(RPM_OP) / moment_arm(lambda x: shoulder_length(MOUNT, x), 95.0)), 2),
                base=base_drive(), power_A=power_budget(), stability_full_reach_200g=round(stability(10.0, -30.0, 0.2)[0], 2),
                gripper=gripper_grip(), rated_payload_kg=RATED_PAYLOAD_KG)
