"""Generate every deliverable (CAD exports, drawings, renders, sections, animations, viewers, charts, BOMs, wiring)."""
from __future__ import annotations

import csv
import io
import json
import math
from pathlib import Path

import cadquery as cq
import imageio.v2 as imageio
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from . import analysis as AN
from . import drawings, export, render, wiring
from .actuator import SCREWS, VARIANTS, Actuator
from .assembly import ActuatorAsm, ArmAsm
from .cadparts import PRINT
from .geometry import CQ, Part, cq_of, mesh_of
from .kinematics import (L1, L2, L3, MOUNT, T1_RANGE, T2_RANGE, Z_S, elbow_length, points, pose_allowed, shoulder_length, t2_min_table)
from .style import AXIS, CRIT, SERIES, TEXT, TEXT2, style

ROOT = Path(__file__).resolve().parents[1]
ACT_COMMON = [("act_rear_clevis", "act_rear_clevis", {}, "act_small", 1), ("act_motor_plate", "act_motor_plate", {}, "act_small", 1),
              ("act_nut_carrier", "act_nut_carrier", {}, "carrier", 1), ("act_front_cap", "act_front_cap", {}, "act_small", 1),
              ("act_rod_end", "act_rod_end", {}, "act_small", 1)]
ARM_PARTS = [("base_plate", "base_plate", {}, "base", 1), ("base_tray", "base_tray", {}, "enclosure", 1), ("ballast_box", "ballast_box", {}, "enclosure", 1), ("turntable_disk", "turntable_disk", {}, "disk", 1),
             ("tower_plate_left", "tower_plate", dict(side=1), "plate", 1),
             ("tower_plate_right", "tower_plate", dict(side=-1), "plate", 1), ("upper_arm_plate_left", "upper_arm_plate", dict(side=1), "plate", 1),
             ("upper_arm_plate_right", "upper_arm_plate", dict(side=-1), "plate", 1), ("forearm_plate_left", "forearm_plate", dict(side=1), "plate", 1),
             ("forearm_plate_right", "forearm_plate", dict(side=-1), "plate", 1), ("wrist_bracket", "wrist_bracket", {}, "plate", 1),
             ("gripper_palm", "gripper_base", {}, "gripper", 1), ("gripper_finger_left", "gripper_finger", dict(side=1), "gripper", 1),
             ("gripper_finger_right", "gripper_finger", dict(side=-1), "gripper", 1), ("joystick_box", "joystick_box", {}, "enclosure", 1)]
FILL = dict(housing=0.55, act_small=0.7, carrier=1.0, plate=0.55, base=0.4, disk=0.55, gripper=0.65, enclosure=0.35)
POSES = {"ready": (45.0, -80.0, 0.0, 0.0), "full_reach": (10.0, -30.0, 0.0, 0.0), "high": (90.0, -60.0, 30.0, 0.5), "folded": (60.0, -135.0, -40.0, 1.0),
         "pick_low": (30.0, -70.0, 60.0, 1.0)}


def _dir(*p):
    d = ROOT.joinpath(*p)
    d.mkdir(parents=True, exist_ok=True)
    return d


def _export(name, b, kw, prof, qty, stl, step, rows, group):
    spec = CQ(b, **kw)
    m = mesh_of(spec).copy()
    m.apply_translation([-m.bounds.mean(0)[0], -m.bounds.mean(0)[1], -m.bounds[0][2]])
    m.export(stl / f"{name}.stl")
    cq.exporters.export(cq.Workplane().add(cq_of(spec)), str(step / f"{name}.step"))
    ext = np.sort(m.extents)[::-1]
    ps = PRINT.get(prof, {})
    dens = 1.27e-3 if ps.get("material", "PLA").startswith("PETG") else 1.24e-3
    g = abs(m.volume) * dens * FILL.get(prof, 0.5)
    rows.append(dict(group=group, file=name, profile=prof, qty=qty, bbox_mm=" x ".join(f"{x:.1f}" for x in ext), watertight=bool(m.is_watertight),
                     fits_250=bool(ext.max() <= 250), grams=round(g, 1), material=ps.get("material", "PLA"), layer_mm=ps.get("layer_mm", 0.2),
                     walls=ps.get("walls", 3), infill_pct=ps.get("infill_pct", 20), orientation=ps.get("orientation", ""), supports=ps.get("supports", "none")))


def export_parts(log):
    act, arm = [], []
    stl, step = _dir("cad", "actuator", "common", "stl"), _dir("cad", "actuator", "common", "step")
    for name, b, kw, prof, q in ACT_COMMON:
        _export(name, b, kw, prof, q, stl, step, act, "actuator")
    for v, a in VARIANTS.items():
        stl, step = _dir("cad", "actuator", v, "stl"), _dir("cad", "actuator", v, "step")
        _export(f"act_housing_{v}", "act_housing", dict(stroke=a.stroke), "housing", 1, stl, step, act if v == "LA-80" else [], v)
    # the other variants' housings are listed separately (they are alternatives, not extra parts)
    alt = []
    for v, a in VARIANTS.items():
        if v != "LA-80":
            _export(f"act_housing_{v}", "act_housing", dict(stroke=a.stroke), "housing", 1, _dir("cad", "actuator", v, "stl"), _dir("cad", "actuator", v, "step"),
                    alt, v)
    stl, step = _dir("cad", "arm", "stl"), _dir("cad", "arm", "step")
    for name, b, kw, prof, q in ARM_PARTS:
        _export(name, b, kw, prof, q, stl, step, arm, "arm")
    log(f"  {len(act) + len(alt) + len(arm)} part files")
    return act, alt, arm


# ------------------------------------------------------------------ charts
def _save(fig, path):
    fig.tight_layout()
    fig.savefig(path, facecolor="white")
    plt.close(fig)


def chart_lead(path, rows):
    fig, axs = plt.subplots(1, 3, figsize=(14, 4.0), dpi=130)
    labels = [r["screw"].replace(" (selected)", "\n(selected)") for r in rows]
    x = np.arange(len(rows))
    cols = [SERIES[1] if "selected" in r["screw"] else SERIES[0] for r in rows]
    for ax, k, lab, fmt in ((axs[0], "speed", "extension speed (mm/s)", "{:.1f}"), (axs[1], "force", "continuous force (N, SF 2)", "{:.0f}"),
                            (axs[2], "eff", "screw efficiency (raising)", "{:.2f}")):
        v = [r[k] for r in rows]
        ax.bar(x, v, color=cols, width=0.6)
        for xi, vi, r in zip(x, v, rows):
            ax.text(xi, vi * 1.02, fmt.format(vi) + ("" if k != "eff" else ("\nself-locking" if r["self_locking"] else "\nback-drives")), ha="center",
                    va="bottom", fontsize=7.5, color=TEXT)
        ax.set_xticks(x); ax.set_xticklabels(labels, fontsize=7.5); ax.set_ylim(0, max(v) * 1.35)
        style(ax, lab); ax.grid(axis="x", visible=False)
    fig.suptitle(f"Lead-screw pitch vs speed and force at {AN.RPM_OP:.0f} rpm (NEMA17-34, analytical, mu 0.20 assumed)", x=0.01, ha="left", fontsize=11,
                 weight="bold")
    _save(fig, path)


def chart_torque_force(path):
    rpm, v, F, T = AN.force_speed_curve()
    fig, axs = plt.subplots(1, 2, figsize=(13, 4.4), dpi=130)
    ax = axs[0]
    tq = np.linspace(0, 0.25, 50)
    for k, (name, s) in enumerate(SCREWS.items()):
        a = Actuator(80.0, screw=s)
        ax.plot(tq, tq * a.mech_advantage, color=SERIES[k], lw=2, label=name)
    Tav = AN.MOTOR.torque_at(AN.RPM_OP)
    ax.axvline(Tav, color=AXIS, ls="--", lw=1); ax.text(Tav + 0.003, 30, f"motor torque at {AN.RPM_OP:.0f} rpm\n{Tav:.3f} N m", fontsize=7.5, color=TEXT2)
    ax.axvline(Tav / 2, color=CRIT, ls=":", lw=1); ax.text(Tav / 2 + 0.003, 230, "design torque (SF 2)", fontsize=7.5, color=CRIT)
    ax.set_xlabel("motor torque (N m)"); ax.set_ylabel("axial force (N)"); ax.set_ylim(0, 330)
    style(ax, "Motor torque vs actuator force", "F = 2 pi eta T / lead (analytical)"); ax.legend(frameon=False, fontsize=8)
    ax = axs[1]
    ax.plot(v, F, color=SERIES[1], lw=2, label="continuous force, SF 2 (T8x2)")
    ax.axvline(v[np.argmin(abs(rpm - AN.RPM_OP))], color=AXIS, ls="--", lw=1)
    ax.text(v[np.argmin(abs(rpm - AN.RPM_OP))] + 0.3, F.max() * 0.3, f"operating\n{AN.RPM_OP:.0f} rpm", fontsize=7.5, color=TEXT2)
    ax.set_xlabel("extension speed (mm/s)"); ax.set_ylabel("force (N)"); ax.set_ylim(0, F.max() * 1.2)
    style(ax, "Force-speed curve (LA-80)", "Assumed 12 V stepper pull-out curve: flat to 150 rpm, then falling"); ax.legend(frameon=False, fontsize=8)
    _save(fig, path)


def chart_position_angle(path):
    a = VARIANTS[MOUNT.shoulder]
    fig, axs = plt.subplots(1, 2, figsize=(13, 4.2), dpi=130)
    for ax, (lab, rng, f, unit) in zip(axs, (("shoulder", T1_RANGE, lambda t: shoulder_length(MOUNT, t), "theta1"),
                                             ("elbow", T2_RANGE, lambda t: elbow_length(MOUNT, t), "theta2"))):
        t = np.linspace(rng[0] - 8, rng[1] + 8, 200)
        L = np.array([f(x) for x in t]) - a.L_retracted
        ax.plot(t, L, color=SERIES[0], lw=2)
        ax.axhspan(0, a.stroke, color=SERIES[2], alpha=0.08)
        ax.axhline(0, color=AXIS, lw=1); ax.axhline(a.stroke, color=AXIS, lw=1)
        ax.axvspan(*rng, color=SERIES[0], alpha=0.05)
        ax.text(rng[0] + 1, a.stroke + 2, f"stroke {a.stroke:.0f} mm", fontsize=7.5, color=TEXT2)
        ax.set_xlabel(f"{unit} (deg)  -  shaded: joint range"); ax.set_ylabel("actuator extension (mm)")
        style(ax, f"{lab.capitalize()} actuator position vs joint angle", "Exact pin geometry (law of cosines)")
    _save(fig, path)


def chart_payload(path):
    ev = AN.extension_vs_payload()
    fig, axs = plt.subplots(1, 2, figsize=(13, 4.4), dpi=130)
    ax = axs[0]
    ax.plot(ev[:, 0] + L3, ev[:, 3] * 1000, color=SERIES[0], lw=2, label="actuator-limited payload")
    ax.axhline(AN.RATED_PAYLOAD_KG * 1000, color=CRIT, ls="--", lw=1.2)
    ax.text(ev[0, 0] + L3, AN.RATED_PAYLOAD_KG * 1000 + 30, f"rated payload {AN.RATED_PAYLOAD_KG * 1000:.0f} g (gripper-limited)", fontsize=7.5, color=CRIT)
    ax.set_xlabel("horizontal reach to the gripper tip (mm), wrist at shoulder height"); ax.set_ylabel("payload (g)"); ax.set_ylim(0, None)
    style(ax, "Arm extension vs payload", "Includes the arm self-weight; actuators at SF 2. Analytical")
    ax.legend(frameon=False, fontsize=8)
    ax = axs[1]
    pm = AN.payload_map(30, 40)
    sc = ax.scatter(pm[:, 2], pm[:, 3], c=np.minimum(pm[:, 6], 2.0) * 1000, cmap="Blues", s=14, vmin=0, vmax=2000)
    fig.colorbar(sc, ax=ax, label="actuator-limited payload (g)")
    ax.plot([0], [Z_S], "o", color=TEXT); ax.text(4, Z_S + 6, "shoulder", fontsize=7.5)
    ax.add_patch(plt.Rectangle((-120, 0), 240, 20, color="#999999", alpha=0.5)); ax.text(-115, 24, "base + turntable", fontsize=7)
    ax.set_aspect("equal"); ax.set_xlabel("wrist x (mm)"); ax.set_ylabel("wrist z (mm)")
    style(ax, "Allowed workspace (wrist point)", "Joint + coupled limits applied; colour = payload")
    _save(fig, path)


def chart_force_angle(path):
    sh, el = AN.force_vs_angle()
    cap = AN.capacity()
    fig, axs = plt.subplots(1, 2, figsize=(13, 4.2), dpi=130)
    for ax, data, lab, xl in ((axs[0], sh, "Shoulder actuator force vs theta1 (forearm horizontal)", "theta1 (deg)"),
                              (axs[1], el, "Elbow actuator force vs theta2 (theta1 = 50)", "theta2 (deg)")):
        for k, (p, d) in enumerate(data.items()):
            ax.plot(d[:, 0], d[:, 1], color=SERIES[k], lw=2, label=f"payload {p * 1000:.0f} g")
        for s_ in (1, -1):
            ax.axhline(s_ * cap, color=CRIT, ls="--", lw=1)
        ax.text(ax.get_xlim()[0] if False else data[0.0][0, 0], cap * 0.92, f"safe actuator load +-{cap:.0f} N", fontsize=7.5, color=CRIT)
        ax.axhline(0, color=AXIS, lw=0.8)
        ax.set_xlabel(xl); ax.set_ylabel("axial force (N), + push / - pull"); ax.set_ylim(-cap * 1.15, cap * 1.15)
        style(ax, lab, "Static, includes the arm self-weight. Analytical"); ax.legend(frameon=False, fontsize=8)
    _save(fig, path)


def chart_stability(path):
    st = AN.stability_vs_reach()
    fig, ax = plt.subplots(figsize=(7.6, 4.2), dpi=140)
    for k, (p, d) in enumerate(st.items()):
        ax.plot(d[:, 0], d[:, 1], color=SERIES[k], lw=2, label=f"payload {p * 1000:.0f} g")
    ax.axhline(1.0, color=CRIT, ls="--", lw=1.2); ax.text(ax.get_xlim()[0] if False else st[0.0][0, 0], 1.15, "tipping (SF = 1)", fontsize=7.5, color=CRIT)
    ax.axhline(2.0, color=AXIS, ls=":", lw=1); ax.text(st[0.0][0, 0], 2.15, "target SF 2 (unclamped)", fontsize=7.5, color=TEXT2)
    ax.set_yscale("log"); ax.set_ylim(0.5, 60)
    ax.set_xlabel("horizontal reach to the gripper tip (mm), wrist 80 mm above the base"); ax.set_ylabel("tipping safety factor")
    style(ax, "Base stability vs reach (arm over the flat edge, unclamped)", f"Base mass {AN.M.base} kg assumed; clamp the base for heavier work")
    ax.legend(frameon=False, fontsize=8)
    _save(fig, path)


def chart_power(path, pw):
    fig, ax = plt.subplots(figsize=(8.6, 3.8), dpi=140)
    y = np.arange(len(pw))[::-1]
    v = list(pw.values())
    ax.barh(y, v, color=SERIES[0], height=0.6)
    for yi, vi in zip(y, v):
        ax.text(vi + 0.04, yi, f"{vi:.2f} A  ({vi * 12:.0f} W)", va="center", fontsize=8)
    ax.set_yticks(y); ax.set_yticklabels(list(pw), fontsize=8); ax.set_xlim(0, max(v) * 1.35); ax.set_xlabel("12 V supply current (A)")
    style(ax, "Power consumption by operating state", "Estimated from motor resistance and typical servo currents (12 V 5 A supply)")
    ax.grid(axis="y", visible=False)
    _save(fig, path)


def actuator_drawing(path):
    from .cadparts import _x
    fig, axs = plt.subplots(3, 1, figsize=(14, 8.6), dpi=110)
    for ax, (v, a) in zip(axs, VARIANTS.items()):
        x = _x(a.stroke)
        segs = [(0, x["plate0"], 21, "#222222", "motor"), (x["plate0"], x["h0"], 22, SERIES[0], "plate"), (x["h0"], x["h1"], 16, "#2a64c0", "housing"),
                (x["h1"], x["cap1"], 22, SERIES[0], "cap")]
        for x0, x1, h, c, lab in segs:
            ax.add_patch(plt.Rectangle((x0, -h), x1 - x0, 2 * h, color=c, alpha=0.85))
        ax.add_patch(plt.Rectangle((x["cap1"], -6), a.L_retracted - x["cap1"] - 8, 12, color="#b8b8b8"))
        ax.add_patch(plt.Rectangle((x["cap1"] + a.stroke * 0 - 0, -6), a.L_extended - x["cap1"] - 8, 12, fill=False, ls="--", ec="#888"))
        for px in (0, a.L_retracted, a.L_extended):
            ax.add_patch(plt.Circle((px, 0), 3, color="white", ec=TEXT, lw=1))
        ax.annotate("", (0, 30), (a.L_retracted, 30), arrowprops=dict(arrowstyle="<->", lw=0.8))
        ax.text(a.L_retracted / 2, 33, f"retracted {a.L_retracted:.0f}", ha="center", fontsize=8)
        ax.annotate("", (0, 44), (a.L_extended, 44), arrowprops=dict(arrowstyle="<->", lw=0.8))
        ax.text(a.L_extended / 2, 47, f"extended {a.L_extended:.0f} (stroke {a.stroke:.0f})", ha="center", fontsize=8)
        ax.annotate("", (x["h0"], -30), (x["h1"], -30), arrowprops=dict(arrowstyle="<->", lw=0.8))
        ax.text((x["h0"] + x["h1"]) / 2, -40, f"housing {a.L_housing:.0f}", ha="center", fontsize=8)
        ax.set_xlim(-15, 370); ax.set_ylim(-48, 56); ax.set_aspect("equal"); ax.axis("off")
        ax.set_title(f"{v}: pin-to-pin {a.L_retracted:.0f} - {a.L_extended:.0f} mm; section 44 x 44 (flanges), 32 x 32 housing; 6 mm pins", loc="left",
                     fontsize=9, color=TEXT)
    fig.suptitle("Actuator family: key dimensions (mm)", x=0.01, ha="left", fontsize=12, weight="bold")
    _save(fig, path)


def arm_drawing(path):
    fig, ax = plt.subplots(figsize=(12, 8), dpi=110)
    for (t1, t2, c, lab) in ((45, -80, TEXT, "ready"), (10, -30, SERIES[0], "full reach"), (90, -60, SERIES[1], "high")):
        S, E, W, T = points(t1, t2)
        P = np.array([S, E, W, T])
        ax.plot(P[:, 0], P[:, 1], "-o", color=c, lw=2.2, ms=4, label=f"{lab} ({t1:.0f}, {t2:.0f})")
    pm = AN.payload_map(25, 30)
    ax.scatter(pm[:, 4], pm[:, 5], s=3, color=SERIES[2], alpha=0.35, label="gripper-tip workspace (allowed)")
    ax.add_patch(plt.Rectangle((-120, -45), 240, 45, color="#cccccc")); ax.text(-110, -30, "base tray + plate 240 x 240", fontsize=8)
    ax.add_patch(plt.Rectangle((-85, 14), 170, 6, color="#999999"))
    ax.annotate("", (0, -55), (L1 + L2 + L3, -55), arrowprops=dict(arrowstyle="<->")); ax.text((L1 + L2 + L3) / 2, -68, f"max reach {L1 + L2 + L3:.0f} from the axis", ha="center")
    ax.annotate("", (-150, 0), (-150, Z_S), arrowprops=dict(arrowstyle="<->")); ax.text(-170, Z_S / 2, f"shoulder {Z_S:.0f}", rotation=90, va="center")
    ax.text(250, 330, f"L1 = {L1:.0f} (upper arm)\nL2 = {L2:.0f} (forearm)\nL3 = {L3:.0f} (wrist + gripper)\n"
            f"theta1 {T1_RANGE[0]:.0f}..{T1_RANGE[1]:.0f} deg, theta2 {T2_RANGE[0]:.0f}..{T2_RANGE[1]:.0f} deg\nbase yaw +-160 deg", fontsize=9)
    ax.set_aspect("equal"); ax.legend(frameon=False, fontsize=8, loc="upper left"); style(ax, "Arm general arrangement - side view (mm)")
    _save(fig, path)


class _Sheet:
    def __init__(self, title, items):
        self.title = title
        self.parts = [Part(n, f"P{k + 1:02d}", "pla", s, np.eye(4), desc=n.replace("_", " ")) for k, (n, s) in enumerate(items)]


class _Sub:
    """A subset of an assembly (joint / base / gripper sub-assemblies)."""
    def __init__(self, asm, title, slug, keep):
        self.title, self.slug, self.id = title, slug, 0
        self.parts = [p for p in asm.parts if keep(p)]

    def parts_at(self, s):
        return [(p, np.eye(4)) for p in self.parts]


SUBS = {
    "base_assembly": ("Base assembly (tray, plate, lazy susan, base drive, turntable)", lambda p: p.category in ("base", "turntable")),
    "shoulder_joint": ("Shoulder joint (towers, upper-arm plates, stub pins, shoulder actuator)",
                       lambda p: p.category in ("shoulder", "upper") or p.group == "act_sh" or p.name in ("pin_G1", "pin_P1")),
    "elbow_joint": ("Elbow joint (upper-arm + forearm plates, elbow actuator)",
                    lambda p: p.category in ("upper", "fore", "elbow") or p.group == "act_el" or p.name in ("pin_G2", "pin_P2")),
    "gripper_assembly": ("Wrist + gripper assembly", lambda p: p.category in ("wrist", "gripper")),
}


def subassemblies(log):
    arm = ArmAsm(*POSES["ready"])
    ad, rd = _dir("cad", "assemblies", "subassemblies"), _dir("renders", "subassemblies")
    for slug, (title, keep) in SUBS.items():
        sub = _Sub(arm, title, slug, keep)
        export.combined(sub, 0.0).export(ad / f"{slug}.stl")
        render.render(sub, rd / f"{slug}.png", 0.0, (24, -60), size=(8, 6.5), title=title)
    log("  sub-assemblies")


def assembly_steps(log):
    sd = _dir("docs", "images", "assembly")
    a = ActuatorAsm("LA-80", 0.3)
    names = {1: "rear clevis + motor", 2: "motor plate + thrust bearing", 3: "housing, nut carrier, nut, limit switches", 4: "tube, front cap, bushing",
             5: "rod-end clevis"}
    for k in range(1, 6):
        render.render(a, sd / f"actuator_step{k}.png", 0.0, (22, -62), size=(8, 4.2), steps=k, highlight_step=k, title=f"Actuator step {k}: {names[k]}")
    arm = ArmAsm(*POSES["ready"])
    names = {1: "base tray + base plate", 2: "lazy susan + base motor + pulley", 3: "turntable + rim belt", 4: "tower plates", 5: "upper-arm plates + shoulder pins",
             6: "forearm plates + elbow pins", 7: "wrist servo + bracket", 8: "gripper", 9: "shoulder actuator + pins", 12: "elbow actuator"}
    for k in (1, 2, 3, 4, 5, 6, 7, 8, 9, 12):
        stp = k if k < 9 else (13 if k == 9 else 18)
        render.render(arm, sd / f"arm_step{k:02d}.png", 0.0, (24, -60), size=(7.5, 6.5), steps=stp,
                      highlight_step=None if k >= 9 else k, title=f"Arm step {k}: {names[k]}")
    log("  assembly steps")


# ------------------------------------------------------------------ animations
def _frame(design, s, view, bnd, title, sub=""):
    fig = plt.figure(figsize=(6.6, 5.2), dpi=85)
    ax = fig.add_subplot(111, projection="3d")
    polys, cols = render.collect(design, s)
    render.draw(ax, polys, cols, bnd)
    ax.view_init(*view)
    fig.text(0.02, 0.96, title, fontsize=10, weight="bold", va="top")
    if sub:
        fig.text(0.02, 0.91, sub, fontsize=8, color=TEXT2, va="top")
    fig.subplots_adjust(0, 0, 1, 1)
    buf = io.BytesIO(); fig.savefig(buf, format="png", facecolor="white"); plt.close(fig); buf.seek(0)
    return imageio.imread(buf)


def arm_path():
    """Demo path through allowed poses (joint interpolation, every intermediate pose checked)."""
    keys = [(45, -80, 0, 0), (25, -50, 40, 0), (12, -32, 70, 0.0), (12, -32, 70, 1.0), (60, -100, 20, 1.0), (85, -70, -50, 1.0), (40, -75, -90, 0.0),
            (45, -80, 0, 0)]
    pts = []
    for a, b in zip(keys[:-1], keys[1:]):
        for u in np.linspace(0, 1, 7, endpoint=False):
            p = tuple(np.array(a) + u * (np.array(b) - np.array(a)))
            assert pose_allowed(p[0], p[1]), p
            pts.append(p)
    return pts


def animations(log):
    pts = arm_path()
    arm = ArmAsm(*pts[0]); arm.pose_fn = lambda s: pts[min(int(round(s)), len(pts) - 1)]
    bnd = np.concatenate([render.collect(ArmAsm(*p), 0.0)[0] for p in ((10, -30, 0, 0), (90, -60, 0, 0), (10, -30, 90, 0), (10, -30, -90, 0))])
    frames = [_frame(arm, float(k), (24, -60), bnd, "Linear-actuator arm: demo path", f"theta1 {p[0]:.0f}  theta2 {p[1]:.0f}  yaw {p[2]:.0f}")
              for k, p in enumerate(pts)]
    imageio.mimsave(_dir("animations") / "arm_demo.gif", frames, duration=0.12, loop=0)
    act = ActuatorAsm("LA-80", 0.0); act.pose_fn = lambda s: s
    us = np.r_[np.linspace(0, 1, 12), np.linspace(1, 0, 12)]
    bnd = np.concatenate([render.collect(ActuatorAsm("LA-80", e), 0.0)[0] for e in (0.0, 1.0)])
    frames = [_frame(act, float(u), (22, -62), bnd, "LA-80 linear actuator: full stroke", f"extension {u * 80:.0f} mm") for u in us]
    imageio.mimsave(_dir("animations") / "actuator_stroke.gif", frames, duration=0.1, loop=0)
    log("  animations")


def build_all(log=print):
    dd = _dir("data")
    act_rows, alt_rows, arm_rows = export_parts(log)
    with open(dd / "printed_parts.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(arm_rows[0])); w.writeheader(); w.writerows(act_rows + alt_rows + arm_rows)
    with open(dd / "actuators.csv", "w", newline="") as f:
        rows = []
        for v, a in VARIANTS.items():
            r = dict(variant=v, **Actuator(a.stroke, microstep=AN.MICROSTEP).table(AN.RPM_OP), tube_mm=round(a.tube_length, 1), screw_mm=round(a.screw_length, 1))
            rows.append(r)
        w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
    summ = AN.summary()
    t1s, t2m = t2_min_table()
    from .kinematics import allowed_fraction
    (dd / "analysis.json").write_text(json.dumps(dict(summary=summ, actuators=rows, lead_comparison=AN.lead_comparison(), t2_min_table=dict(t1=t1s, t2_min=t2m),
                                                      allowed_fraction=round(allowed_fraction(), 3), mount=MOUNT.__dict__,
                                                      printed_arm_g=round(sum(r["grams"] * r["qty"] for r in arm_rows)),
                                                      printed_actuator_g=round(sum(r["grams"] * r["qty"] for r in act_rows))), indent=1, default=float))
    ch = _dir("charts")
    chart_lead(ch / "lead_pitch_vs_speed.png", AN.lead_comparison())
    chart_torque_force(ch / "motor_torque_vs_force.png")
    chart_position_angle(ch / "actuator_position_vs_joint_angle.png")
    chart_payload(ch / "arm_extension_vs_payload.png")
    chart_force_angle(ch / "joint_angle_vs_actuator_force.png")
    chart_stability(ch / "base_stability_vs_reach.png")
    chart_power(ch / "power_consumption.png", summ["power_A"])
    log("  charts")
    dr = _dir("drawings")
    actuator_drawing(dr / "actuator_dimensions.png")
    arm_drawing(dr / "arm_general_arrangement.png")
    drawings.pla_sheet(_Sheet("Actuator printed parts (LA-80)", [(n, CQ(b, **kw)) for n, b, kw, _, _ in ACT_COMMON] + [("act_housing_LA-80", CQ("act_housing", stroke=80.0))]),
                       dr / "actuator_parts_dimensions.png")
    drawings.pla_sheet(_Sheet("Arm printed parts", [(n, CQ(b, **kw)) for n, b, kw, _, _ in ARM_PARTS]), dr / "arm_parts_dimensions.png")
    from . import bom
    cost = bom.write(act_rows, arm_rows, _dir("bom"))
    (dd / "cost.json").write_text(json.dumps(cost, indent=1))
    el = _dir("electronics", "wiring")
    wiring.arm_diagram(el / "arm_wiring.png", summ["power_A"])
    wiring.actuator_test_diagram(el / "actuator_test_wiring.png")
    rd, ad, ed, sd, sec = _dir("renders"), _dir("cad", "assemblies"), _dir("cad", "exploded"), _dir("cad", "step", "assemblies"), _dir("sections")
    for v in VARIANTS:
        for e, lab in ((0.0, "retracted"), (1.0, "extended")):
            a = ActuatorAsm(v, e)
            export.combined(a, 0.0).export(ad / f"actuator_{v}_{lab}.stl")
    a = ActuatorAsm("LA-80", 0.5)
    render.render(a, rd / "actuator_LA-80.png", 0.0, (22, -62), size=(9, 4.6), title="LA-80 linear actuator (half extended)")
    render.render(a, rd / "actuator_exploded.png", 0.0, (22, -62), size=(11, 4.6), explode=1.0, title="LA-80 exploded along its axis")
    export.combined(a, 0.0, explode=1.0).export(ed / "actuator_LA-80_exploded.stl")
    render.section(a, sec / "actuator_section.png", 0.0, title="LA-80 section through the axis (y = 0): screw, nut carrier, tube, bushing")
    for name, p in POSES.items():
        arm = ArmAsm(*p)
        export.combined(arm, 0.0).export(ad / f"arm_{name}.stl")
        render.render(arm, rd / f"arm_{name}.png", 0.0, (24, -60), size=(8, 7), title=f"Arm pose '{name}': theta1 {p[0]:.0f}, theta2 {p[1]:.0f}, yaw {p[2]:.0f}")
    arm = ArmAsm(*POSES["ready"])
    render.render(arm, rd / "arm_side.png", 0.0, "front", size=(9, 7), title="Side elevation (ready pose)")
    render.render(arm, rd / "arm_exploded.png", 0.0, (24, -60), size=(10, 8), explode=1.0, title="Arm exploded view")
    export.combined(arm, 0.0, explode=1.0).export(ed / "arm_exploded.stl")
    render.section(arm, sec / "arm_midplane_section.png", 0.0, title="Arm mid-plane section (y = 0): both actuators share the plane")
    render.section(arm, sec / "arm_plate_section.png", 26.5, title="Section at y = 26.5: upper-arm plate, tower and forearm plates")
    export.export_step(arm, sd)
    export.export_step(ActuatorAsm("LA-80", 0.0), sd)
    pts = arm_path()
    av = ArmAsm(*pts[0]); av.pose_fn = lambda s: pts[min(int(round(s * (len(pts) - 1))), len(pts) - 1)]
    export.viewer(av, ad / "arm_viewer.html", frames=tuple(np.linspace(0, 1, 9)))
    xv = ActuatorAsm("LA-80", 0.0); xv.pose_fn = lambda s: s
    export.viewer(xv, ad / "actuator_viewer.html", frames=(0.0, 0.5, 1.0))
    subassemblies(log)
    assembly_steps(log)
    log("  renders, sections, STEP, viewers")
    animations(log)
    return act_rows, alt_rows, arm_rows, summ, cost
