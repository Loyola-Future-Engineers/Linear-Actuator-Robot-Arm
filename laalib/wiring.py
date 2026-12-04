"""Wiring / power-distribution diagrams and pin tables (matplotlib block diagrams)."""
from __future__ import annotations

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch

from .style import TEXT, TEXT2

RED, BLK, YEL, BLU, GRN, ORG, PUR = "#c0392b", "#222222", "#d4a017", "#2471a3", "#1e8449", "#d35400", "#7d3c98"


def _box(ax, x, y, w, h, title, lines=(), fc="#f4f6f7"):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.02,rounding_size=0.15", fc=fc, ec="#555", lw=1))
    ax.text(x + w / 2, y + h - 0.25, title, ha="center", va="top", fontsize=9, weight="bold", color=TEXT)
    for i, l in enumerate(lines):
        ax.text(x + 0.15, y + h - 0.65 - 0.32 * i, l, ha="left", va="top", fontsize=7, family="monospace", color=TEXT)


def _wire(ax, pts, c, lw=1.8, label=None):
    xs, ys = zip(*pts)
    ax.plot(xs, ys, color=c, lw=lw, solid_capstyle="round")
    if label:
        i = (len(pts) - 2) // 2
        ax.text((pts[i][0] + pts[i + 1][0]) / 2, (pts[i][1] + pts[i + 1][1]) / 2 + 0.12, label, fontsize=6.5, color=c, ha="center")


def arm_diagram(path, power):
    fig, ax = plt.subplots(figsize=(16, 9.2), dpi=130)
    ax.set_xlim(0, 24); ax.set_ylim(0, 13.5); ax.axis("off")
    _box(ax, 0.3, 10.0, 3.4, 2.6, "12 V 5 A PSU", ["barrel 5.5 x 2.1", "(wall adapter)"], "#fdebd0")
    _box(ax, 4.3, 10.0, 3.2, 2.6, "Fuse 5 A + rocker", ["main switch"], "#fadbd8")
    _box(ax, 8.1, 10.0, 4.0, 2.6, "E-STOP (latching)", ["NC pole 1: 12 V motor feed", "NC pole 2: loop to A5"], "#fadbd8")
    _box(ax, 12.8, 9.0, 5.2, 3.6, "CNC Shield V3 on Uno", ["X  A4988 -> shoulder actuator", "Y  A4988 -> elbow actuator", "Z  A4988 -> base NEMA 17",
                                                         "MS1 jumper only = half step", "Vref: 0.8 A/phase (act.), 1.0 A (base)"], "#eaf2f8")
    _box(ax, 18.7, 9.0, 5.0, 3.6, "Steppers", ["LA-80 shoulder: NEMA17-34 + T8x2", "LA-80 elbow:    NEMA17-34 + T8x2", "Base: NEMA17-40, 20 T -> 267 T",
                                             "(belt glued round the rim)"], "#eaf2f8")
    _box(ax, 0.3, 5.6, 3.4, 2.8, "Buck 12 -> 5 V 5 A", ["servo supply only", "(not via the Uno 5 V)"], "#f4f6f7")
    _box(ax, 4.3, 3.2, 7.8, 5.4, "Arduino Uno (under the shield)", ["D2/D5  X step/dir   D3/D6 Y   D4/D7 Z   D8 EN",
                                                                    "D9   shoulder limits (2 x NC in series)", "D10  elbow limits (2 x NC in series)",
                                                                    "D11  base home cam switch", "D12  wrist-roll servo signal", "D13  gripper servo signal",
                                                                    "A0 yaw  A1 reach  A2 height  A3 roll", "A4  gripper button (to GND)",
                                                                    "A5  E-stop sense loop (HIGH = tripped)", "USB  serial 115200 (commands)"], "#f5eef8")
    _box(ax, 12.8, 3.6, 5.2, 3.8, "Joystick box (cable 1.5 m)", ["2 x analog thumb joysticks", "  J1 X/Y -> A0 / A3", "  J2 X/Y -> A1 / A2",
                                                               "button -> A4", "5 V, GND from the shield"], "#e9f7ef")
    _box(ax, 18.7, 3.6, 5.0, 3.8, "Servos", ["MG90S wrist roll (D12)", "MG996R gripper (D13)", "5 V from the 5 A buck", "common GND with the Uno"], "#e9f7ef")
    _box(ax, 18.7, 0.4, 5.0, 2.6, "Limit switches (NC)", ["each actuator: retract + extend", "wired in series to its pin;", "base: cam switch"], "#fef9e7")
    _wire(ax, [(3.7, 11.3), (4.3, 11.3)], RED, 3, "+12 V")
    _wire(ax, [(7.5, 11.3), (8.1, 11.3)], RED, 3)
    _wire(ax, [(12.1, 11.3), (12.8, 11.3)], RED, 3, "VMOT")
    _wire(ax, [(18.0, 10.8), (18.7, 10.8)], ORG, 2.4, "A/B coils x 3")
    _wire(ax, [(6.0, 10.0), (6.0, 9.2), (2.0, 9.2), (2.0, 8.4)], RED, 2, "+12 V (before E-stop)")
    _wire(ax, [(6.6, 10.0), (6.6, 8.6)], RED, 1.6, "Uno VIN")
    _wire(ax, [(3.7, 7.0), (4.0, 7.0), (4.0, 2.6), (16.0, 2.6), (16.0, 3.0), (20.2, 3.0), (20.2, 3.6)], ORG, 1.8, "5 V servo")
    _wire(ax, [(12.1, 4.2), (12.8, 4.2)], GRN, 1.2, "A0-A4")
    _wire(ax, [(12.1, 7.6), (12.5, 7.6), (12.5, 8.4), (18.4, 8.4), (18.4, 5.6), (18.7, 5.6)], BLU, 1.2, "D12 / D13")
    _wire(ax, [(10.1, 10.0), (10.1, 8.6)], PUR, 1.2, "A5 loop")
    _wire(ax, [(12.1, 6.4), (12.4, 6.4), (12.4, 1.7), (18.7, 1.7)], YEL, 1.2, "D9 / D10 / D11")
    ax.text(12, 13.2, "Linear-actuator arm: wiring and power distribution (common ground)", ha="center", fontsize=12, weight="bold", color=TEXT)
    txt = "; ".join(f"{k}: {v} A" for k, v in power.items())
    ax.text(0.3, 0.15, "Estimated 12 V supply current - " + txt, fontsize=7, color=TEXT2, wrap=True)
    fig.savefig(path, facecolor="white", bbox_inches="tight")
    plt.close(fig)


def actuator_test_diagram(path):
    fig, ax = plt.subplots(figsize=(13, 6.2), dpi=130)
    ax.set_xlim(0, 19); ax.set_ylim(0, 9); ax.axis("off")
    _box(ax, 0.3, 5.8, 3.2, 2.4, "12 V 2 A PSU", ["+ 5 A fuse"], "#fdebd0")
    _box(ax, 4.2, 4.6, 5.4, 3.6, "Uno + CNC Shield (X only)", ["D2/D5 step/dir, D8 EN", "D9  retract switch (NC)", "D10 extend switch (NC)",
                                                             "A0 speed pot, A1/A2 jog", "D12/D13 HX711 (optional)"], "#eaf2f8")
    _box(ax, 10.4, 5.4, 4.0, 2.8, "Actuator under test", ["NEMA17-34 + T8x2", "2 limit switches", "LA-50 / 80 / 120"], "#eaf2f8")
    _box(ax, 15.0, 5.4, 3.7, 2.8, "Load cell (opt.)", ["S-type 50 kg", "+ HX711 board", "push / stall test"], "#e9f7ef")
    _box(ax, 4.2, 0.6, 5.4, 3.0, "Controls", ["10 k pot -> A0", "jog EXT button -> A1", "jog RET button -> A2", "(to GND, internal pull-ups)"], "#f4f6f7")
    _box(ax, 10.4, 0.6, 4.0, 3.0, "PC (USB serial)", ["home / go / cycle", "stall / load / cal", "log measured data"], "#f5eef8")
    _wire(ax, [(3.5, 7.0), (4.2, 7.0)], RED, 3, "+12 V")
    _wire(ax, [(9.6, 7.4), (10.4, 7.4)], ORG, 2.4, "coils")
    _wire(ax, [(9.6, 5.8), (10.4, 5.8)], YEL, 1.2, "D9/D10")
    _wire(ax, [(14.4, 6.8), (15.0, 6.8)], GRN, 1.2, "force")
    _wire(ax, [(6.9, 4.6), (6.9, 3.6)], GRN, 1.2, "A0-A2")
    _wire(ax, [(9.6, 5.0), (12.4, 5.0), (12.4, 3.6)], BLU, 1.2, "USB")
    ax.text(9.5, 8.75, "Actuator test bench wiring (firmware/actuator_test)", ha="center", fontsize=12, weight="bold", color=TEXT)
    fig.savefig(path, facecolor="white", bbox_inches="tight")
    plt.close(fig)


PINS = [("D2 / D5", "X step / dir", "shoulder actuator (A4988 on the CNC shield)"), ("D3 / D6", "Y step / dir", "elbow actuator"),
        ("D4 / D7", "Z step / dir", "base NEMA 17"), ("D8", "EN (active LOW)", "all three drivers"),
        ("D9", "X limit", "shoulder retract + extend switches, NC in series"), ("D10", "Y limit", "elbow retract + extend switches, NC in series"),
        ("D11", "Z limit", "base home cam switch (pressed for yaw < 0)"), ("D12", "SpnEn header", "wrist-roll servo signal"),
        ("D13", "SpnDir header", "gripper servo signal"), ("A0", "Abort header", "joystick 1 X: base yaw rate"),
        ("A1", "Hold header", "joystick 2 X: reach (wrist x)"), ("A2", "Resume header", "joystick 2 Y: height (wrist z)"),
        ("A3", "CoolEn header", "joystick 1 Y: wrist roll"), ("A4", "SDA header", "gripper toggle button (to GND)"),
        ("A5", "SCL header", "E-stop sense loop (NC to GND; HIGH = tripped)")]


def pin_table_md():
    rows = ["| Uno pin | CNC-shield label | Function |", "|---|---|---|"]
    rows += [f"| {a} | {b} | {c} |" for a, b, c in PINS]
    return "\n".join(rows)
