"""Bills of materials: Section 1 (one actuator) and Section 2 (the arm).  Canadian retail ESTIMATES (late 2026), not
quotes; no product links (none verified)."""
from __future__ import annotations

import csv
from pathlib import Path

COLS = ["Part ID", "Component", "Description", "Dimensions (mm)", "Material", "Qty", "Unit cost (CAD)", "Total cost (CAD)",
        "Supplier", "Product link", "Manufacturing / purchasing notes"]

ACTUATOR = [   # per actuator
    ("A-C01", "NEMA 17 stepper, 34 mm body, integrated T8x2 lead screw", "1.0 A/phase, ~0.28 N m holding; screw cut to length", "42 x 42 x 34",
     "-", 1, 24.0, "3D-printer / CNC supplier", "order the screw >= the 'screw' length in data/actuators.csv"),
    ("A-H01", "T8 brass flange nut (lead 2 mm)", "usually included with the motor", "22 flange", "brass", 1, 3.0, "CNC supplier", ""),
    ("A-H02", "F8-16M thrust ball bearing", "8 x 16 x 5", "8 x 16 x 5", "steel", 1, 2.0, "bearing supplier", ""),
    ("A-H03", "Aluminium tube 12 x 1 mm", "extension rod, cut to the 'tube' length", "12 OD x 10 ID", "6061 Al", 1, 5.0, "metal supplier",
     "deburr; one 1 m length makes 5 tubes"),
    ("A-H04", "Bronze sleeve bushing 12 x 18 x 8", "front guide", "12 x 18 x 8", "sintered bronze", 1, 3.0, "bearing supplier", "oil-impregnated"),
    ("A-E01", "Microswitch with lever (KW11 / SS-5)", "retract + extend limits, wired NC", "12.8 x 5.8 x 6.5", "-", 2, 1.0, "electronics retailer", ""),
    ("A-H05", "M3 screws (8 x 10, 8 x 16), 4 x M3 heat-set inserts, M4 x 20 cross-bolt", "", "-", "steel", 1, 3.0, "hardware", ""),
    ("A-H06", "PTFE / lithium grease", "screw + nut lubrication", "-", "-", 1, 0.5, "hardware", "share one tube"),
]

ARM = [
    ("E01", "Arduino Uno R3 (or compatible)", "controller (Uno chosen per the project requirements)", "69 x 53", "-", 1, 18.0, "electronics retailer", ""),
    ("E02", "CNC Shield V3 + 3 x A4988 drivers", "X shoulder, Y elbow, Z base", "-", "-", 1, 15.0, "electronics retailer",
     "add heatsinks; set Vref before connecting motors"),
    ("E03", "12 V 5 A power supply + DC jack", "", "-", "-", 1, 20.0, "electronics retailer", ""),
    ("E04", "Buck converter 12 -> 5 V 5 A (XL4015 type)", "servo supply (MG996R stalls at ~2.5 A)", "-", "-", 1, 7.0, "electronics retailer",
     "set to 5.0-5.5 V before connecting the servos"),
    ("E05", "Latching E-stop 22 mm, 2 x NC", "pole 1 cuts the 12 V motor feed; pole 2 sense loop", "22", "-", 1, 9.0, "electronics retailer", ""),
    ("E06", "Rocker switch + inline 5 A fuse", "", "-", "-", 1, 4.0, "electronics retailer", ""),
    ("E07", "MG90S metal-gear micro servo", "wrist roll", "22.8 x 12.2 x 28", "-", 1, 7.0, "hobby retailer", ""),
    ("E11", "MG996R metal-gear servo", "gripper (drives the left finger gear directly)", "40.7 x 19.7 x 42.9", "-", 1, 12.0, "hobby retailer", ""),
    ("E08", "Analog thumb joystick module", "", "-", "-", 2, 3.0, "electronics retailer", ""),
    ("E09", "Push button 12 mm + microswitch (base home cam)", "", "-", "-", 1, 2.0, "electronics retailer", ""),
    ("E10", "8-core cable 1.5 m, Dupont / JST leads, heat-shrink", "joystick box + wiring", "-", "-", 1, 12.0, "electronics retailer", ""),
    ("M01", "NEMA 17 stepper, 40 mm body, 5 mm shaft", "base rotation", "42 x 42 x 40", "-", 1, 16.0, "3D-printer supplier", ""),
    ("H01", "GT2 20 T pulley, 5 mm bore, 6 mm belt", "base drive", "16 OD", "Al", 1, 3.0, "3D-printer supplier", ""),
    ("H02", "GT2 6 mm open belt, 1 m", "glued teeth-out round the turntable rim (267 T ring)", "6 wide", "rubber / glass fibre", 1, 5.0,
     "3D-printer supplier", "CA glue + 2 M3 clamp screws at the joint"),
    ("H03", "Lazy-susan bearing 6 in (152 mm)", "turntable", "152 x 152 x 8", "steel", 1, 8.0, "hardware", ""),
    ("H04", "608-2RS bearing", "shoulder + elbow (4 stub pins)", "8 x 22 x 7", "steel", 4, 1.0, "bearing supplier", ""),
    ("H05", "8 mm steel rod 150 mm", "shoulder / elbow stub pins (2 x 17, 2 x 14.5 mm) + spares", "8", "steel", 1, 5.0, "metal supplier",
     "or 4 x M8 shoulder bolts"),
    ("H06", "6 mm steel rod 300 mm + 8 e-clips", "actuator pins G1 74, P1 56, G2 56, P2 69 mm", "6", "steel", 1, 6.0, "metal supplier", ""),
    ("H07", "M3 / M4 screws, nuts, heat-set inserts, rubber feet", "", "-", "steel", 1, 15.0, "hardware", ""),
    ("H08", "TPU pad strip / grip tape", "gripper finger pads", "-", "TPU", 1, 2.0, "hobby retailer", ""),
    ("H09", "Steel ballast 0.5 kg (M10 washers or steel shot)", "in the ballast box: stability with the rated payload", "-", "steel", 1, 6.0,
     "hardware", ""),
]


def _printed_rows(rows, prefix):
    out = []
    for k, r in enumerate(rows):
        q = int(r["qty"]); g = float(r["grams"]) * q
        rate = 28 if str(r["material"]).startswith("PETG") else (40 if "TPU" in str(r["material"]) else 25)
        c = g / 1000 * rate
        out.append([f"{prefix}{k + 1:02d}", r["file"], "printed", r["bbox_mm"], r["material"], q, f"{c / max(q, 1):.2f}", f"{c:.2f}", "printed in-house", "",
                    f"~{r['grams']} g each; {r['layer_mm']} mm, {r['walls']} walls, {r['infill_pct']} %; {r['orientation']}; supports: {r['supports']}"])
    return out, sum(float(r["grams"]) * int(r["qty"]) for r in rows), sum(float(x[7]) for x in out)


def _write(out, name, title, purchased, printed, notes):
    with open(out / f"{name}.csv", "w", newline="") as f:
        w = csv.writer(f); w.writerow(COLS)
        for pid, comp, desc, dims, mat, q, u, sup, note in purchased:
            w.writerow([pid, comp, desc, dims, mat, q, f"{u:.2f}", f"{q * u:.2f}", sup, "", note])
        w.writerows(printed)
    md = [f"## {title}\n", "| " + " | ".join(COLS) + " |", "|" + "---|" * len(COLS)]
    md += ["| " + " | ".join(str(x) for x in [pid, comp, desc, dims, mat, q, f"{u:.2f}", f"{q * u:.2f}", sup, "", note]) + " |"
           for pid, comp, desc, dims, mat, q, u, sup, note in purchased]
    md += ["| " + " | ".join(str(x) for x in r) + " |" for r in printed]
    md += ["", *notes, ""]
    return md


def write(act_rows, arm_rows, out: Path):
    out.mkdir(parents=True, exist_ok=True)
    pa, g_a, c_a = _printed_rows(act_rows, "A-P")
    pr, g_r, c_r = _printed_rows(arm_rows, "P")
    buy_a = sum(q * u for (*_, q, u, _s, _n) in ACTUATOR)
    buy_r = sum(q * u for (*_, q, u, _s, _n) in ARM)
    act_total = buy_a + c_a
    arm_total = buy_r + c_r + 2 * act_total
    md = ["# Bills of materials\n", "Canadian retail **estimates** (late 2026), not quotes. No product links are given because none were verified.\n",
          "| Item | Cost (CAD) |", "|---|---|", f"| One LA-80 actuator (purchased {buy_a:.0f} + filament {c_a:.1f}) | {act_total:.0f} |",
          f"| Arm without actuators (purchased {buy_r:.0f} + filament {c_r:.0f}) | {buy_r + c_r:.0f} |", f"| 2 actuators | {2 * act_total:.0f} |",
          f"| **Complete arm** | **{arm_total:.0f}** |", "",
          f"Printed mass: one actuator {g_a:.0f} g of filament; arm structure {g_r:.0f} g.\n"]
    md += _write(out, "bom_actuator", "Section 1: one linear actuator (LA-80; LA-50 / LA-120 differ only in the housing, screw and tube lengths)",
                 ACTUATOR, pa, ["Test bench extras (not part of the arm): a second Uno + CNC shield or A4988 board, a 10 k pot, 2 buttons and, optionally, "
                                "an S-type 50 kg load cell + HX711 (~$15)."])
    md += _write(out, "bom_arm", "Section 2: robot arm (plus 2 x the actuator BOM above)", ARM, pr,
                 ["The arm uses two LA-80 actuators (shoulder and elbow): add 2 x the Section 1 list."])
    (out / "README.md").write_text("\n".join(md) + "\n")
    return dict(actuator=round(act_total, 2), arm_without_actuators=round(buy_r + c_r, 2), arm_total=round(arm_total, 2),
                filament_g_actuator=round(g_a), filament_g_arm=round(g_r))
