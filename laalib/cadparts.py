"""CadQuery builders.  Actuator local frame: axis along +x, rear pin at the origin, pins along y.
Arm frame: x forward, y left, z up; arm plane y = 0 (before base rotation); pins along y.

Twin-plate construction: upper-arm plates at y = +-(20..25), forearm plates at y = +-(13..17), tower plates at
y = +-(28..33); both actuators run in the mid-plane between the plates (housing 32 wide)."""
from __future__ import annotations

import math

import cadquery as cq
import numpy as np

from .actuator import (HOUSING_SPARE, L_CAP, L_CARRIER, L_MOTOR, L_PLATE, TUBE_OUT, VARIANTS, X_CLEVIS, X_ROD_PIN, Actuator)
from .kinematics import L1, L2, L3, MOUNT, Z_S

TOL = dict(bearing=0.10, pin=0.15, slide=0.30, bushing=0.10, tube=0.20)
HOUS_W = 32.0
ARM_Y = (24.0, 29.0)       # upper-arm plate y range (each side): clears the 44 mm actuator flanges
FORE_Y = (30.5, 34.5)      # forearm plates OUTSIDE the upper-arm plates: they never sweep through the P1 / G2 pins
TOWER_Y = (32.0, 37.0)

PRINT = {
    "housing": dict(material="PETG", orientation="on its side (slot up)", supports="none", infill_pct=40, walls=4, layer_mm=0.2),
    "act_small": dict(material="PETG", orientation="flat", supports="none", infill_pct=60, walls=4),
    "carrier": dict(material="PETG", orientation="nut flange down", supports="none", infill_pct=100, layer_mm=0.16),
    "plate": dict(material="PETG", orientation="flat", supports="none", infill_pct=40, walls=4),
    "base": dict(material="PLA", orientation="flat", supports="none", infill_pct=25, walls=4, layer_mm=0.24),
    "disk": dict(material="PETG", orientation="flat", supports="none", infill_pct=40, walls=4),
    "gripper": dict(material="PETG", orientation="flat", supports="none", infill_pct=50, walls=4),
    "enclosure": dict(material="PLA", orientation="open side up", supports="none", infill_pct=20),
}


def box(lx, ly, lz, x=0.0, y=0.0, z=0.0):
    return cq.Workplane("XY").box(lx, ly, lz).translate((x, y, z))


def cyl_x(r, L, y=0.0, z=0.0, x0=0.0):
    return cq.Workplane("YZ").center(y, z).circle(r).extrude(L).translate((x0, 0, 0))


def cyl_y(r, L, x=0.0, z=0.0, y=0.0):
    return cq.Workplane("XZ").center(x, z).circle(r).extrude(L / 2, both=True).translate((0, y, 0))


def cyl_z(r, L, x=0.0, y=0.0, z0=0.0):
    return cq.Workplane("XY").center(x, y).circle(r).extrude(L).translate((0, 0, z0))


# ------------------------------------------------------------------ actuator (Section 1)
def _x(stroke):
    a = Actuator(stroke)
    x_motor0 = X_CLEVIS
    x_plate0 = x_motor0 + L_MOTOR
    x_h0 = x_plate0 + L_PLATE
    x_h1 = x_h0 + a.L_housing
    x_cap1 = x_h1 + L_CAP
    return dict(motor0=x_motor0, plate0=x_plate0, h0=x_h0, h1=x_h1, cap1=x_cap1, nut0=x_h0 + HOUSING_SPARE, act=a)


def act_rear_clevis(w=12.0):
    """Rear mounting bracket: clevis tongue (6 mm pin) + plate bolted to the motor's back (4 x M3, 31 mm square)."""
    c = box(4.0, 42.0, 42.0, x=X_CLEVIS - 2.0).edges("|X").fillet(4)
    c = c.union(box(X_CLEVIS + 6.0, w, 16.0, x=(X_CLEVIS - 4.0) / 2 - 3.0)).union(cyl_y(8.0, w))
    c = c.cut(cyl_y(3.0 + TOL["pin"], w + 2))
    for sy in (-1, 1):
        for sz in (-1, 1):
            c = c.cut(cyl_x(1.7, 8, y=sy * 15.5, z=sz * 15.5, x0=X_CLEVIS - 6))
    return c


def act_motor_plate(stroke=80.0):
    """Bolts to the motor face (4 x M3) and to the housing flange; seat for the F8-16M thrust bearing."""
    x = _x(stroke)
    p = box(L_PLATE, 44.0, 44.0, x=x["plate0"] + L_PLATE / 2).edges("|X").fillet(4)
    p = p.cut(cyl_x(11.1, 3.0, x0=x["plate0"] - 0.01))                                   # motor boss (22 mm)
    p = p.cut(cyl_x(8.0 + TOL["bearing"] / 2, L_PLATE - 3.0 + 0.02, x0=x["plate0"] + 3.0)) # F8-16M (16 x 5)
    p = p.cut(cyl_x(4.5, 20, x0=x["plate0"] - 5))
    for sy in (-1, 1):
        for sz in (-1, 1):
            p = p.cut(cyl_x(1.7, 20, y=sy * 15.5, z=sz * 15.5, x0=x["plate0"] - 5))          # to the motor (countersunk)
            p = p.cut(cyl_x(1.4, 20, y=sy * 19.0, z=sz * 19.0, x0=x["plate0"] - 5))          # housing flange screws (tapped)
    return p


def act_housing(stroke=80.0):
    """Printed housing: square tube 32 x 32 (bore 24) with the anti-rotation slot (6 mm, top), limit-switch pockets
    at both ends of the nut travel, flanges for the motor plate and the front cap, 6 mm side mounting holes."""
    x = _x(stroke)
    L = x["act"].L_housing
    h = box(L, HOUS_W, HOUS_W, x=x["h0"] + L / 2).edges("|X").fillet(3)
    h = h.union(box(4.0, 44.0, 44.0, x=x["h0"] + 2.0).edges("|X").fillet(4)).union(box(4.0, 44.0, 44.0, x=x["h1"] - 2.0).edges("|X").fillet(4))
    h = h.cut(cyl_x(12.0 + TOL["slide"] / 2, L + 2, x0=x["h0"] - 1))
    h = h.cut(box(L + 2, 6.4, 7.0, x=x["h0"] + L / 2, z=13.5))                           # keyway slot (anti-rotation), open on top
    h = h.cut(box(L - 4.0, 5.0, 7.0, x=x["h0"] + L / 2, y=-12.5, z=6.0))                 # side slot for the limit-switch tab
    for xs in (x["h0"] + 11.0, x["h1"] - 11.0):
        h = h.cut(box(13.4, 8.0, 7.0, x=xs, y=-(HOUS_W / 2 + 0.5), z=6.0))               # microswitch pockets (side, through the wall)
    for sy in (-1, 1):
        for sz in (-1, 1):
            h = h.cut(cyl_x(1.7, 6, y=sy * 19.0, z=sz * 19.0, x0=x["h0"] - 1)).cut(cyl_x(1.7, 6, y=sy * 19.0, z=sz * 19.0, x0=x["h1"] - 5))
    return h


def act_nut_carrier():
    """Holds the T8 brass flange nut (22 mm flange recessed, 4 x M3); key rides in the top slot and the switch tab in
    the side slot (both anti-rotation); 8 mm socket clamps the 12 mm aluminium tube."""
    c = cyl_x(11.8, L_CARRIER).union(box(L_CARRIER, 6.0, 7.0, x=L_CARRIER / 2, z=12.0))
    c = c.union(box(L_CARRIER * 0.6, 3.0, 5.0, x=L_CARRIER / 2, y=-12.0, z=6.0))
    c = c.cut(cyl_x(5.25, L_CARRIER + 2, x0=-1)).cut(cyl_x(11.25, 4.0, x0=-0.01))
    c = c.cut(cyl_x(6.0 + TOL["tube"] / 2, 8.0, x0=L_CARRIER - 8.0 + 0.01))
    for k in range(4):
        a = math.radians(45 + 90 * k)
        c = c.cut(cyl_x(1.4, 10, y=8.0 * math.cos(a), z=8.0 * math.sin(a), x0=3))
    return c


def act_front_cap():
    """Front cap: bolts to the housing flange; holds a 12 mm bronze bushing for the extension tube; wiper lip."""
    c = box(L_CAP, 44.0, 44.0, x=L_CAP / 2).edges("|X").fillet(4)
    c = c.cut(cyl_x(9.0 + TOL["bushing"] / 2, L_CAP + 2, x0=-1)).cut(cyl_x(6.2, L_CAP + 4, x0=-2))
    for sy in (-1, 1):
        for sz in (-1, 1):
            c = c.cut(cyl_x(1.7, L_CAP + 2, y=sy * 19.0, z=sz * 19.0, x0=-1))
    return c


def act_rod_end(w=12.0):
    """Front clevis tongue on the tube end (M4 cross-bolt), 6 mm pin."""
    r = cyl_x(9.0, 8.0, x0=-8.0)
    r = r.union(box(X_ROD_PIN + 2.0, w, 16.0, x=(X_ROD_PIN - 2.0) / 2)).union(cyl_y(8.0, w, x=X_ROD_PIN))
    r = r.cut(cyl_x(6.0 + TOL["tube"] / 2, 8.5, x0=-8.0 - 0.01))
    return r.cut(cyl_y(3.0 + TOL["pin"], w + 2, x=X_ROD_PIN)).cut(cyl_y(2.1, 30, x=-4.0))


def nema17_lead(stroke=80.0):
    x = _x(stroke)
    a = x["act"]
    m = box(L_MOTOR, 42.3, 42.3, x=x["motor0"] + L_MOTOR / 2).edges("|X").chamfer(4)
    m = m.union(cyl_x(11.0, 2.0, x0=x["plate0"] - 0.01))
    return m.union(cyl_x(4.0, a.screw_length, x0=x["plate0"] + 1.0))


def t8_nut():
    return cyl_x(5.1, 15.0).union(cyl_x(11.0, 3.5)).cut(cyl_x(4.0, 20, x0=-2))


def thrust_bearing():
    return cyl_x(8.0, 5.0).cut(cyl_x(4.0, 7, x0=-1))


def al_tube(L=120.0):
    return cyl_x(6.0, L).cut(cyl_x(5.0, L + 2, x0=-1))


def bushing12():
    return cyl_x(9.0, L_CAP - 2.0).cut(cyl_x(6.0 + 0.05, L_CAP, x0=-1))


def microswitch():
    return box(12.8, 5.8, 6.5)     # local centre; placed outside the housing wall, lever reaching into the tab slot


# ------------------------------------------------------------------ arm (Section 2)
def base_plate(W=240.0, t=6.0):
    """Stable base: 240 x 240 x 6, 4 clamp slots / screw holes at the corners, turntable bolt circle, motor bracket
    bosses, electronics area, rubber-foot pockets."""
    p = box(W, W, t, z=t / 2).edges("|Z").fillet(14)
    for sx in (-1, 1):
        for sy in (-1, 1):
            p = p.cut(box(24.0, 8.0, t + 2, x=sx * (W / 2 - 18), y=sy * (W / 2 - 10), z=t / 2))
            p = p.cut(cyl_z(9.0, 2.0, sx * (W / 2 - 30), sy * (W / 2 - 30), -0.01))
    for k in range(4):
        a = math.radians(45 + 90 * k)
        p = p.cut(cyl_z(2.1, t + 2, 66 * math.cos(a), 66 * math.sin(a), -1))
    bx = -(85.0 + 1.4 + 6.37 + 0.3)                                           # base motor hangs UNDER the plate (inside the tray)
    p = p.cut(cyl_z(11.5, t + 2, bx, 0.0, -1))                                # NEMA 17 boss + shaft
    for sx in (-1, 1):
        for sy in (-1, 1):
            p = p.cut(cyl_z(1.7, t + 2, bx + sx * 15.5, sy * 15.5, -1))       # 4 x M3 into the motor face
    p = p.cut(cyl_z(4.1, t + 2, z0=-1))
    return p.union(cyl_z(3.5, 6.0, 80.0, 0.0, t - 0.01))                     # base hard-stop post (meets the turntable lug)


Z_PLATE, Z_SUSAN, Z_DISK = 6.0, 14.0, 20.0      # base plate top, lazy-susan top, turntable top


def turntable_disk(D=170.0, t=6.0):
    """Rotating platform (z 14-20) on a 6 in lazy-susan bearing; centre pivot bolt; a GT2 belt glued teeth-OUT
    around the rim is the 267-tooth 'ring gear' meshed by the 20 T motor pulley (13.4 : 1); hard-stop lug."""
    d = cyl_z(D / 2, t, z0=Z_SUSAN).cut(cyl_z(4.1, t + 2, z0=Z_SUSAN - 1))
    for k in range(4):
        a = math.radians(90 * k + 45)
        d = d.cut(cyl_z(2.1, t + 2, 66 * math.cos(a), 66 * math.sin(a), Z_SUSAN - 1))
    for sx in (-1, 1):                                   # tower-plate bolt slots
        for sy in (-1, 1):
            d = d.cut(cyl_z(1.7, t + 2, sx * 25.0, sy * 40.5, Z_SUSAN - 1))
    return d.union(box(7.0, 7.0, 6.5, x=-80.0, z=Z_SUSAN - 3.0))      # hard-stop lug (hits the base-plate post at yaw ~ +-172 deg)


def tower_plate(side=1):
    """Shoulder tower plate (yoke): 608 seat for the 8 mm shoulder pin at S, 6 mm pin for the shoulder actuator at
    G1, hard stops for the upper arm at 5 / 100 deg."""
    y0 = side * TOWER_Y[0] + (0 if side > 0 else -(TOWER_Y[1] - TOWER_Y[0]))
    t = TOWER_Y[1] - TOWER_Y[0]
    gx, gz = MOUNT.G1
    pts = [(-40.0, Z_DISK + 6.0), (45.0, Z_DISK + 6.0), (45.0, gz + 14), (16.0, Z_S + 12), (-16.0, Z_S + 12), (-40.0, 60.0)]
    p = cq.Workplane("XZ").polyline(pts).close().extrude(-t).translate((0, y0, 0)).edges("|Y").fillet(6)
    p = p.cut(cyl_y(11.0 + TOL["bearing"] / 2, 30, x=0, z=Z_S, y=side * 34.5))
    p = p.cut(cyl_y(3.0 + TOL["pin"], 30, x=gx, z=gz, y=side * 34.5))
    p = p.union(box(70.0, t + 8.0, 6.0, x=0.0, y=side * 34.5, z=Z_DISK + 3.0))      # foot flange (outboard)
    for x in (-25.0, 25.0):
        p = p.cut(cyl_z(1.7, 20, x=x, y=side * 40.5, z0=Z_DISK - 2))
    return p


def upper_arm_plate(side=1):
    """Upper-arm side plate: 608 seats at the shoulder (S) and elbow (E), 6 mm pins for the shoulder actuator (P1)
    and the elbow actuator's rear pin (G2); lightening windows; spacer holes."""
    t = ARM_Y[1] - ARM_Y[0]
    y0 = side * ARM_Y[0] + (0 if side > 0 else -t)
    gx, gz = MOUNT.G2
    px, pz = MOUNT.P1
    pts = [(gx - 9, gz + 10), (gx - 10, -14), (L1 * 0.5, -30.0), (px + 10, pz - 10), (L1 + 12, -12), (L1 + 12, 12), (L1 * 0.5, 16.0), (0, 20)]
    p = cq.Workplane("XZ").polyline(pts).close().extrude(-t).translate((0, y0, 0)).edges("|Y").fillet(5)
    for (x, z, r) in ((0, 0, 11.0 + TOL["bearing"] / 2), (L1, 0, 11.0 + TOL["bearing"] / 2), (px, pz, 3.0 + TOL["pin"]), (gx, gz, 3.0 + TOL["pin"])):
        p = p.cut(cyl_y(r, 30, x=x, z=z, y=side * 26.5))
    for x in (60.0, 115.0):
        p = p.cut(cyl_y(8.0, 30, x=x, z=-4.0, y=side * 26.5))
    for x in (35.0, 145.0):
        p = p.cut(cyl_y(1.7, 30, x=x, z=10.0, y=side * 26.5))
    return p


def arm_spacer(L=40.0):
    """(Not used in the arm: the mid-plane is reserved for the actuators.)"""
    return cyl_y(4.0, L).cut(cyl_y(1.7, L + 2))


def forearm_plate(side=1):
    """Forearm side plate: elbow pin (8 mm, runs in the upper arm's 608s), lever to the elbow-actuator pin P2 behind
    the elbow, wrist-servo bracket holes at the far end."""
    t = FORE_Y[1] - FORE_Y[0]
    y0 = side * FORE_Y[0] + (0 if side > 0 else -t)
    cx, cz = MOUNT.P2
    pts = [(cx - 8, cz + 10), (cx - 8, cz - 10), (0, -12), (L2, -9), (L2 + 6, 0), (L2, 9), (0, 12)]
    p = cq.Workplane("XZ").polyline(pts).close().extrude(-t).translate((0, y0, 0)).edges("|Y").fillet(4)
    p = p.cut(cyl_y(4.0 + TOL["pin"] / 2, 30, x=0, z=0, y=side * 32.5)).cut(cyl_y(3.0 + TOL["pin"], 30, x=cx, z=cz, y=side * 32.5))
    for x in (50.0, 100.0):
        p = p.cut(cyl_y(5.0, 30, x=x, z=0, y=side * 32.5))
    return p.cut(cyl_y(1.7, 30, x=L2 - 6, z=0, y=side * 32.5))


def wrist_bracket():
    """Plate between the forearm plate ends (x = L2-3.3 .. L2+0.7 in forearm coords) holding an MG90S by its flange;
    servo axis along the forearm (wrist ROLL); 2 x M3 into the plates."""
    b = box(4.0, 61.0, 36.0, x=0.0).cut(box(6.0, 12.6, 23.2, x=0.0))
    for sz in (-1, 1):
        b = b.cut(cyl_x(1.0, 6, y=0, z=sz * 13.9, x0=-3))
    return b.cut(cyl_y(1.7, 40, x=0.0, z=15.0)).cut(cyl_y(1.7, 40, x=0.0, z=-15.0))


GRIP_PIVOT_X, GRIP_PIVOT_Y = 38.0, 7.0        # finger pivots in the palm frame (14 T, m 1 gears: centres 14 mm apart)


def gripper_base():
    """Gripper palm (x 0..56, bolts to the wrist-roll horn at x = 0).  An MG996R stands upside down on four 7 mm
    standoffs (flange screws, M3); its output shaft drops through the palm straight into the LEFT finger gear, the
    right finger turns on an M3 shoulder screw and is driven by the gear mesh, so the jaws close symmetrically."""
    g = box(56.0, 44.0, 6.0, x=28.0).edges("|Z").fillet(5)
    for sx in (3.55, 52.05):
        for sy in (2.0, 12.0):
            g = g.union(cyl_z(3.5, 7.0, x=sx, y=sy, z0=3.0 - 0.01).cut(cyl_z(1.25, 10, x=sx, y=sy, z0=2)))
    g = g.cut(cyl_z(6.3, 10, x=GRIP_PIVOT_X, y=GRIP_PIVOT_Y, z0=-5))            # servo shaft boss
    g = g.cut(cyl_z(1.6, 10, x=GRIP_PIVOT_X, y=-GRIP_PIVOT_Y, z0=-5))           # right finger pivot (M3 shoulder screw)
    for sz in (-1, 1):
        g = g.cut(cyl_z(1.0, 10, x=4.0, y=sz * 8.0, z0=-5))                     # horn screws (M2)
    return g.cut(box(14.0, 20.0, 10, x=16.0, y=-12.0))                          # lightening / cable window


def gripper_finger(side=1):
    """Finger (local frame at its pivot): 14 T module-1 gear root, 48 mm arm, inward pad (TPU strip 2 mm).  At zero
    rotation the pad faces meet on the centre line; the left finger's bore takes the servo spline, the right's an M3."""
    teeth = 14
    rp = teeth * 1.0 / 2
    pts = []
    phase = -math.pi / 2 * side + (math.pi / teeth if side < 0 else 0.0)   # tooth on the mesh line (left) / gap (right)
    for k in range(teeth):
        a0 = 2 * math.pi * k / teeth + phase
        for da, r in ((-0.30, rp - 1.25), (-0.17, rp + 1.0), (0.17, rp + 1.0), (0.30, rp - 1.25)):
            a = a0 + da * 2 * math.pi / teeth
            pts.append((r * math.cos(a), r * math.sin(a)))
    gear = cq.Workplane("XY").polyline(pts).close().extrude(5.0).translate((0, 0, -2.5))
    arm = box(44.0, 6.0, 5.0, x=4.0 + 22.0, y=-side * 2.0)
    pad = box(14.0, 4.5, 5.0, x=46.0, y=-side * (GRIP_PIVOT_Y - 2.25 - 0.5))
    f = gear.union(arm).union(pad)
    return f.cut(cyl_z(3.0 if side > 0 else 1.6, 10, z0=-5))


def base_tray(W=240.0, H=45.0, wall=3.0):
    """Base enclosure under the base plate (z -45..0): Uno + CNC shield, 12 V input, fuse, wiring; E-stop and power
    switch on the front face; rubber-foot pockets; low, heavy base = stability."""
    b = box(W, W, H, z=-H / 2).edges("|Z").fillet(14).cut(box(W - 2 * wall, W - 2 * wall, H, z=-H / 2 + wall).edges("|Z").fillet(11))
    b = b.cut(cyl_y(11.2, 10, x=60.0, z=-H / 2, y=-W / 2)).cut(box(19.2, 10, 13.2, x=20.0, y=-W / 2, z=-H / 2))
    b = b.cut(cyl_y(5.6, 10, x=-60.0, z=-H / 2, y=W / 2)).cut(box(14, 10, 12, x=-20.0, y=W / 2, z=-H / 2))
    for k in range(6):
        b = b.cut(box(3, 10, 20, x=-25 + 10 * k, y=-W / 2, z=-H / 2))
    for sx in (-1, 1):
        for sy in (-1, 1):
            b = b.union(cyl_z(6.0, H - wall, sx * (W / 2 - 12), sy * (W / 2 - 12), -H + wall).cut(cyl_z(1.7, 12, sx * (W / 2 - 12), sy * (W / 2 - 12), -10)))
    return b


def ballast_box(L=90.0, W=60.0, H=24.0, wall=2.0):
    """Lidded box in the base tray for 0.5 kg of steel ballast (M10 washers or steel shot): raises the tipping safety
    factor at full reach with the rated 300 g payload from 1.6 to 2.1.  Screws to the tray floor (2 x M3)."""
    b = box(L, W, H, z=H / 2).edges("|Z").fillet(3).cut(box(L - 2 * wall, W - 2 * wall, H, z=H / 2 + wall))
    for sx in (-1, 1):
        b = b.cut(cyl_z(1.7, 5, x=sx * (L / 2 - 8), z0=-1))
    return b


def joystick_box(L=120.0, W=70.0, H=34.0, wall=2.2):
    b = box(L, W, H, z=H / 2).edges("|Z").fillet(8).cut(box(L - 2 * wall, W - 2 * wall, H, z=H / 2 - wall))
    for x in (-32.0, 32.0):
        b = b.cut(cyl_z(13.0, 6, x=x, z0=H - 4))
    return b.cut(cyl_z(11.2, 6, x=0, y=18, z0=H - 4))


BASE_MOTOR_X = -(85.0 + 1.4 + 6.37 + 0.3)        # pulley meshes with the rim belt


def motor_bracket():
    """Base-drive bracket: plate (z 22-27) holding a NEMA 17 face-down; pulley below meshes with the rim belt.  The
    legs stand OUTSIDE the turntable radius (back wall + two short side legs); slotted feet set the mesh."""
    x0 = BASE_MOTOR_X
    m = box(46.0, 46.0, 5.0, x=x0, z=24.5).cut(cyl_z(11.5, 8, x=x0, z0=20))
    for sx in (-1, 1):
        for sy in (-1, 1):
            m = m.cut(cyl_z(1.7, 8, x=x0 + sx * 15.5, y=sy * 15.5, z0=20))
    m = m.union(box(5.0, 46.0, 17.5, x=x0 - 20.5, z=Z_PLATE + 8.75))
    for sy in (-1, 1):
        m = m.union(box(14.0, 5.0, 17.5, x=x0 - 16.0, y=sy * 20.5, z=Z_PLATE + 8.75))
    m = m.union(box(12.0, 46.0, 4.0, x=x0 - 27.0, z=Z_PLATE + 2.0))
    for sy in (-1, 1):
        m = m.cut(box(4.0, 8.0, 6.0, x=x0 - 29.0, y=sy * 15.0, z=Z_PLATE + 2.0))
    return m


def rim_belt(D=170.0):
    """GT2 belt glued teeth-out around the turntable rim (modelled as a 1.4 mm ring, 6 mm tall)."""
    return cyl_z(D / 2 + 1.4, 6.0, z0=Z_SUSAN).cut(cyl_z(D / 2, 8.0, z0=Z_SUSAN - 1))


# ------------------------------------------------------------------ commercial models
def nema17(L=40.0):
    return box(42.3, 42.3, L, z=-L / 2).edges("|Z").chamfer(4).union(cyl_z(11, 2, z0=0)).union(cyl_z(2.5, 22, z0=2))


def lazy_susan():
    return cyl_z(76.0, 8.0).cut(cyl_z(60.0, 10.0, z0=-1))


def gt2_20():
    return cyl_z(6.37, 7.0).cut(cyl_z(2.5, 10, z0=-1))


def mg90s():
    return box(22.8, 12.2, 22.7, z=11.35).union(box(32.2, 12.2, 2.5, z=17.15)).union(box(22.8, 12.2, 4.0, z=24.7)).union(cyl_z(2.4, 3, x=5.5, z0=26.7))


def mg996r():
    """MG996R standard servo (body 40.7 x 19.7 x 36.1, flange 54 long at z 26.6, output 10.2 mm off-centre)."""
    b = box(40.7, 19.7, 36.1, z=18.05).union(box(54.0, 19.7, 2.5, z=27.85)).union(cyl_z(6.0, 3.9, x=10.2, z0=36.1))
    return b.union(cyl_z(2.9, 4.0, x=10.2, z0=40.0))


def pin(d=8.0, L=60.0, y=0.0):
    return cyl_y(d / 2, L, y=y)


def mirrored(src="tower_plate", **kw):
    return getattr(__import__(__name__, fromlist=["x"]), src)(**kw).mirror("XZ")
