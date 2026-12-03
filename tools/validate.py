"""Interference check (manifold3d booleans) of
  * each actuator variant, retracted / half / extended, and
  * the arm over a grid of ALLOWED (theta1, theta2) poses (joint + coupled workspace limits) and several base angles.
Intended contacts are allow-listed explicitly (pins only with the parts they pass through; actuator internals only within
the same actuator).   python tools/validate.py   -> data/interference.json"""
import json
import sys
from pathlib import Path

import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from laalib.assembly import ActuatorAsm, ArmAsm   # noqa: E402
from laalib.kinematics import pose_allowed        # noqa: E402

PINS = {"pin_shoulder": ("tower_", "upper_"), "pin_elbow": ("upper_", "fore_"), "pin_G1": ("tower_", "sh_rear_clevis"),
        "pin_P1": ("upper_", "sh_rod_end"), "pin_G2": ("upper_", "el_rear_clevis"), "pin_P2": ("fore_", "el_rod_end")}
SAME_ACT = [("motor", "thrust"), ("nut", "carrier"), ("tube", "carrier"), ("tube", "bushing"), ("tube", "rod_end"), ("bushing", "front_cap"),
            ("thrust", "motor_plate"), ("motor", "motor_plate"), ("motor", "carrier"), ("motor", "nut"), ("motor", "tube"), ("switch", "housing")]
TOL_MM3 = 1.0


def ok_pair(a, b):
    """Intended contacts: press / slip fits of pins in their bores, the lead screw inside the nut / carrier / tube
    (the screw is modelled as a plain 8 mm rod), bearings in seats, the pulley on the motor shaft."""
    for pa, pb in ((a, b), (b, a)):
        for k, allow in PINS.items():
            if pa.startswith(k) and any(pb.startswith(x) for x in allow):
                return True
    if {a, b} == {"base_pulley", "base_motor"}:
        return True
    pre_a = a[:3] if a[:3] in ("sh_", "el_") else ""
    pre_b = b[:3] if b[:3] in ("sh_", "el_") else ""
    if pre_a == pre_b:
        ra, rb = a[len(pre_a):], b[len(pre_b):]
        return any((ra.startswith(x) and rb.startswith(y)) or (rb.startswith(x) and ra.startswith(y)) for x, y in SAME_ACT)
    return False


def check(asm):
    items = [(p.name, p.mesh) for p in asm.parts]
    B = np.array([m.bounds for _, m in items])
    hits, n = [], 0
    for i in range(len(items)):
        lo, hi = B[i]
        for j in np.where(np.all(B[i + 1:, 0] < hi - 0.05, axis=1) & np.all(B[i + 1:, 1] > lo + 0.05, axis=1))[0] + i + 1:
            a, b = items[i][0], items[j][0]
            if ok_pair(a, b):
                continue
            n += 1
            r = trimesh.boolean.intersection([items[i][1], items[j][1]], engine="manifold")
            v = abs(r.volume) if len(r.faces) else 0.0
            if v > TOL_MM3:
                hits.append(dict(a=a, b=b, mm3=round(float(v), 1)))
    return len(items), n, hits


def cases():
    out = [("actuator", v, e) for v in ("LA-50", "LA-80", "LA-120") for e in (0.0, 0.5, 1.0)]
    grid = [(t1, t2) for t1 in (10, 25, 40, 55, 70, 85, 95) for t2 in (-140, -115, -90, -65, -40, -30) if pose_allowed(t1, t2)]
    out += [("arm", (t1, t2, 0.0, 0.5)) for t1, t2 in grid]
    out += [("arm", (t1, t2, yaw, 1.0)) for (t1, t2) in ((10, -30), (55, -130), (95, -140), (40, -90)) for yaw in (-160.0, 90.0, 160.0)]
    return out


if __name__ == "__main__":
    res, bad = {}, 0
    for c in cases():
        if c[0] == "actuator":
            key = f"actuator {c[1]} ext {c[2]:.1f}"
            parts, n, hits = check(ActuatorAsm(c[1], c[2]))
        else:
            key = "arm t1 %.0f t2 %.0f yaw %.0f" % c[1][:3]
            parts, n, hits = check(ArmAsm(*c[1]))
        bad += len(hits)
        res[key] = dict(parts=parts, pairs_checked=n, interferences=hits)
        print(key, parts, n, hits[:4], flush=True)
    (ROOT / "data" / "interference.json").write_text(json.dumps(dict(tolerance_mm3=TOL_MM3, cases=res, total_interferences=bad), indent=1))
    print("TOTAL INTERFERENCES", bad, "in", len(res), "cases")
