"""Assemblies: ActuatorAsm (Section 1, local frame) and ArmAsm (Section 2).  Actuators in the arm are placed
pin-to-pin with their extension computed from the joint angles, so the CAD, the animation and the interference check
all use the real actuator geometry."""
from __future__ import annotations

import math

import numpy as np

from . import cadparts as C
from .actuator import HOUSING_SPARE, L_CARRIER, VARIANTS
from .geometry import CQ, Part, T_rot, T_translate
from .kinematics import L1, L2, L3, MOUNT, Z_S, elbow_length, points, rot, shoulder_length


def actuator_parts(prefix, stroke, ext, T_world, step0=1, group="act"):
    """Parts of one actuator (local frame: axis +x, rear pin at the origin) placed by T_world; ext in mm (0..stroke)."""
    x = C._x(stroke)
    a = x["act"]
    P = []
    add = P.append
    add(Part(f"{prefix}rear_clevis", "", "pla", CQ("act_rear_clevis"), T_world, desc="Actuator rear clevis", category="actuator", group=group, step=step0))
    add(Part(f"{prefix}motor", "", "commercial", CQ("nema17_lead", stroke=stroke), T_world, desc="NEMA 17 34 mm + integrated T8x2 screw",
             category="actuator", group=group, step=step0))
    add(Part(f"{prefix}motor_plate", "", "pla", CQ("act_motor_plate", stroke=stroke), T_world, desc="Motor plate + thrust seat", category="actuator",
             group=group, step=step0 + 1))
    add(Part(f"{prefix}thrust", "", "hardware", CQ("thrust_bearing"), T_world @ T_translate(x["plate0"] + 3.0, 0, 0),
             desc="F8-16M thrust bearing", category="actuator", group=group, step=step0 + 1))
    add(Part(f"{prefix}housing", "", "act_housing", CQ("act_housing", stroke=stroke), T_world, desc=f"Actuator housing (stroke {stroke:.0f})",
             category="actuator", group=group, step=step0 + 2))
    xc = x["nut0"] + ext
    add(Part(f"{prefix}carrier", "", "pla", CQ("act_nut_carrier"), T_world @ T_translate(xc, 0, 0), desc="Nut carrier (keyed)", category="actuator",
             group=group, step=step0 + 2))
    add(Part(f"{prefix}nut", "", "hardware", CQ("t8_nut"), T_world @ T_translate(xc + 0.2, 0, 0), desc="T8 brass flange nut",
             category="actuator", group=group, step=step0 + 2))
    L_tube = a.tube_length
    add(Part(f"{prefix}tube", "", "hardware", CQ("al_tube", L=round(L_tube, 1)), T_world @ T_translate(xc + L_CARRIER - 8.0, 0, 0),
             desc="Al tube 12 x 1", category="actuator", group=group, step=step0 + 3))
    add(Part(f"{prefix}front_cap", "", "pla", CQ("act_front_cap"), T_world @ T_translate(x["h1"], 0, 0), desc="Front cap + bushing", category="actuator",
             group=group, step=step0 + 3))
    add(Part(f"{prefix}bushing", "", "hardware", CQ("bushing12"), T_world @ T_translate(x["h1"] + 1.0, 0, 0), desc="12 mm bronze bushing",
             category="actuator", group=group, step=step0 + 3))
    x_tube_end = xc + L_CARRIER - 8.0 + L_tube
    add(Part(f"{prefix}rod_end", "", "pla", CQ("act_rod_end"), T_world @ T_translate(x_tube_end, 0, 0), desc="Front clevis (rod end)", category="actuator",
             group=group, step=step0 + 4))
    for k, xs in enumerate((x["h0"] + 11.0, x["h1"] - 11.0)):
        add(Part(f"{prefix}switch{k}", "", "electronics", CQ("microswitch"), T_world @ T_translate(xs, -(C.HOUS_W / 2 + 0.5), 6.0),
                 desc="Limit microswitch", category="actuator", group=group, step=step0 + 2))
    return P, x_tube_end + C.X_ROD_PIN


class ActuatorAsm:
    def __init__(self, variant="LA-80", ext=0.0):
        self.variant = variant
        self.stroke = VARIANTS[variant].stroke
        self.title = f"Linear actuator {variant}"
        self.slug = variant
        self.id = 0
        self.pose_fn = None
        self.parts, self.pin_x = actuator_parts("", self.stroke, ext * self.stroke, np.eye(4))
        for p in self.parts:
            p.explode = (p.step * 25.0, 0.0, 0.0)
        _assign(self.parts)

    def parts_at(self, s):
        if self.pose_fn is None:
            return [(p, np.eye(4)) for p in self.parts]
        new, _ = actuator_parts("", self.stroke, self.pose_fn(s) * self.stroke, np.eye(4))
        new = {p.name: p for p in new}
        return [(p, new[p.name].T @ np.linalg.inv(p.T)) for p in self.parts]


def _frame_between(p_rear, p_front):
    """World frame with x from the rear pin to the front pin, y = arm y (pins along y)."""
    d = np.array([p_front[0] - p_rear[0], 0.0, p_front[1] - p_rear[1]])
    L = np.linalg.norm(d)
    xax = d / L
    yax = np.array([0, 1.0, 0])
    zax = np.cross(xax, yax)
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2] = xax, yax, zax
    T[:3, 3] = (p_rear[0], 0.0, p_rear[1])
    return T, L


def _assign(parts):
    pre = {"pla": "P", "act_housing": "P", "plate": "P", "commercial": "C", "electronics": "E", "hardware": "H", "tpu": "T"}
    seen, n = {}, {}
    for p in parts:
        k = (pre.get(p.kind, "P"), p.spec)
        if k not in seen:
            n[k[0]] = n.get(k[0], 0) + 1
            seen[k] = f"{k[0]}{n[k[0]]:02d}"
        p.pid = seen[k]


def Ry(t):
    return T_rot("y", -t)        # positive t lifts +x toward +z (arm angles)


def Rz(d):
    return T_rot("z", d)


class ArmAsm:
    def __init__(self, t1=45.0, t2=-80.0, yaw=0.0, grip=0.0, title="Linear-actuator robot arm"):
        self.title = title
        self.slug = "arm"
        self.id = 0
        self.pose_fn = None
        self.parts = self._build(t1, t2, yaw, grip)
        _assign(self.parts)

    def _build(self, t1, t2, yaw, grip):
        P = []
        add = P.append
        I = np.eye(4)

        def cq(name, b, kind, T, desc, cat, grp, step, **kw):
            add(Part(name, "", kind, CQ(b, **kw), T, desc=desc, category=cat, group=grp, step=step))
        # fixed base
        cq("base_tray", "base_tray", "pla", I, "Base tray (electronics, E-stop)", "base", "base", 1)
        cq("base_plate", "base_plate", "pla", I, "Base plate 240 x 240", "base", "base", 1)
        cq("ballast_box", "ballast_box", "pla", T_translate(45.0, -70.0, -42.0), "Ballast box (0.5 kg steel)", "base", "base", 1)
        add(Part("lazy_susan", "", "hardware", CQ("lazy_susan"), T_translate(0, 0, C.Z_PLATE), desc="6 in lazy-susan bearing", category="base",
                 group="base", step=2))
        add(Part("base_motor", "", "commercial", CQ("nema17"), T_translate(C.BASE_MOTOR_X, 0, 0.0),
                 desc="NEMA 17 40 mm (base)", category="base", group="base", step=2))
        add(Part("base_pulley", "", "hardware", CQ("gt2_20"), T_translate(C.BASE_MOTOR_X, 0, C.Z_SUSAN), desc="GT2 20 T pulley", category="base",
                 group="base", step=2))
        # rotating
        Y = Rz(yaw)
        cq("turntable", "turntable_disk", "pla", Y, "Turntable disk", "turntable", "turntable", 3)
        cq("rim_belt", "rim_belt", "tpu", Y, "GT2 belt glued round the rim (teeth out)", "turntable", "turntable", 3)
        for s, lab in ((1, "left"), (-1, "right")):
            spec = CQ("tower_plate", side=s)
            add(Part(f"tower_{lab}", "", "plate", spec, Y, desc="Shoulder tower plate", category="shoulder", group="turntable", step=4))
        S, E, W, T = points(t1, t2)
        TS = Y @ T_translate(0, 0, Z_S) @ Ry(t1)
        for s, lab in ((1, "left"), (-1, "right")):
            add(Part(f"upper_{lab}", "", "plate", CQ("upper_arm_plate", side=s), Y @ T_translate(0, 0, Z_S) @ Ry(t1) @ T_translate(0, 0, -Z_S) @ T_translate(0, 0, Z_S),
                     desc="Upper-arm plate", category="upper", group="arm", step=5))
        # stub pins (one per side) keep the mid-plane free for the actuators; the plates are tied by the P1 / G2 pins
        for s, lab in ((1, "left"), (-1, "right")):
            add(Part(f"pin_shoulder_{lab}", "", "hardware", CQ("pin", d=8.0, L=17.0, y=s * 30.5), Y @ T_translate(0, 0, Z_S), desc="8 mm shoulder stub pin",
                     category="shoulder", group="arm", step=5))
        TE = TS @ T_translate(L1, 0, 0) @ Ry(t2)
        for s, lab in ((1, "left"), (-1, "right")):
            add(Part(f"fore_{lab}", "", "plate", CQ("forearm_plate", side=s), TE, desc="Forearm plate", category="fore", group="arm", step=6))
        for s, lab in ((1, "left"), (-1, "right")):
            add(Part(f"pin_elbow_{lab}", "", "hardware", CQ("pin", d=8.0, L=14.5, y=s * 29.25), TE, desc="8 mm elbow stub pin", category="elbow",
                     group="arm", step=6))
        # wrist (roll servo inside the forearm end) + gripper
        cq("wrist_bracket", "wrist_bracket", "pla", TE @ T_translate(L2 - 1.3, 0, 0), "Wrist servo bracket", "wrist", "arm", 7)
        add(Part("wrist_servo", "", "commercial", CQ("mg90s"), TE @ T_translate(L2 - 15.2, 0, 0) @ T_rot("y", 90),
                 desc="MG90S (wrist roll)", category="wrist", group="arm", step=7))
        roll = 0.0
        TG = TE @ T_translate(L2 + 14.5, 0, -5.5) @ T_rot("x", roll)     # on the wrist-servo horn
        cq("gripper_base", "gripper_base", "pla", TG, "Gripper palm", "gripper", "arm", 8)
        add(Part("gripper_servo", "", "commercial", CQ("mg996r"), TG @ T_translate(C.GRIP_PIVOT_X - 10.2, C.GRIP_PIVOT_Y, 39.1) @ T_rot("x", 180),
                 desc="MG996R (gripper)", category="gripper", group="arm", step=8))
        ang = 28.0 - 26.0 * grip                       # 28 deg open .. 2 deg (pads 1 mm apart) closed
        for s, lab in ((1, "left"), (-1, "right")):
            cq(f"finger_{lab}", "gripper_finger", "pla", TG @ T_translate(C.GRIP_PIVOT_X, s * C.GRIP_PIVOT_Y, -6.5) @ Rz(s * ang),
               "Gripper finger (geared)", "gripper", "arm", 8, side=s)
        # actuators
        G1 = np.array(MOUNT.G1)
        P1 = np.array([0, Z_S]) + rot(np.array(MOUNT.P1), math.radians(t1))
        Tw, L = _frame_between(G1, P1)
        a = VARIANTS[MOUNT.shoulder]
        ext = float(np.clip(L - a.L_retracted, 0, a.stroke))
        parts, _ = actuator_parts("sh_", a.stroke, ext, Y @ Tw, 9, "act_sh")
        P += parts
        G2 = np.array([0, Z_S]) + rot(np.array(MOUNT.G2), math.radians(t1))
        Ew = np.array([0, Z_S]) + rot(np.array([L1, 0.0]), math.radians(t1))
        P2 = Ew + rot(np.array(MOUNT.P2), math.radians(t1 + t2))
        Tw2, L2a = _frame_between(G2, P2)
        a2 = VARIANTS[MOUNT.elbow]
        ext2 = float(np.clip(L2a - a2.L_retracted, 0, a2.stroke))
        parts, _ = actuator_parts("el_", a2.stroke, ext2, Y @ Tw2, 14, "act_el")
        P += parts
        for nm, pt, Lp in (("pin_G1", G1, 74.0), ("pin_P1", P1, 56.0), ("pin_G2", G2, 56.0), ("pin_P2", P2, 69.0)):
            add(Part(nm, "", "hardware", CQ("pin", d=6.0, L=Lp), Y @ T_translate(pt[0], 0, pt[1]), desc="6 mm actuator pin", category="pin", group="arm", step=9))
        self.ext = (ext, ext2)
        for p in P:
            c = p.mesh.center_mass
            p.explode = {"base": (0, 0, -60 if p.name == "base_tray" else 0), "turntable": (0, 0, 30), "shoulder": (0, 0, 60), "upper": (0, 0, 110),
                         "fore": (40, 0, 150), "wrist": (80, 0, 170), "gripper": (120, 0, 180), "actuator": (0, 90 if p.group == "act_sh" else -90, 120),
                         "pin": (0, 0, 130), "elbow": (40, 0, 150)}.get(p.category, (0, 0, 0))
        return P

    def parts_at(self, s):
        if self.pose_fn is None:
            return [(p, np.eye(4)) for p in self.parts]
        new = {p.name: p for p in self._build(*self.pose_fn(s))}
        out = []
        for p in self.parts:
            q = new[p.name]
            out.append((p, q.T @ np.linalg.inv(p.T)) if q.spec == p.spec else (q, np.eye(4)))
        return out
