# Printing and manufacturing tolerances

All custom parts are FDM-printed and every part fits a 250 mm cube. The largest are the 240 mm base plate and tray, and the 242 mm upper-arm plate. Per-part grams, bounding box, orientation and settings are listed in [`data/printed_parts.csv`](../data/printed_parts.csv) and the BOMs.

| Profile | Parts | Material | Layer | Walls | Infill | Orientation | Supports |
|---|---|---|---|---|---|---|---|
| housing | actuator housings | PETG | 0.20 | 4 | 40 % | on its side, slot up | none |
| carrier | nut carrier | PETG | 0.16 | 4 | 100 % | nut flange down | none |
| act_small | rear clevis, motor plate, front cap, rod end | PETG | 0.20 | 4 | 60 % | flat | none |
| plate | tower, upper-arm, forearm plates, wrist bracket | PETG | 0.20 | 4 | 40 % | flat (holes vertical) | none |
| base | base plate | PLA | 0.24 | 4 | 25 % | flat | none |
| disk | turntable disk | PETG | 0.20 | 4 | 40 % | flat, lug up | none |
| gripper | palm, fingers | PETG | 0.20 | 4 | 50 % | flat | none |
| enclosure | base tray, ballast box, joystick box | PLA | 0.20 | 3 | 20 % | open side up | none |

**Why PETG for loaded parts:**
* PETG creeps less than PLA under sustained load.
* It survives the warmth of a stepper motor: the NEMA 17 case reaches 50–60 °C in continuous duty, above PLA's glass-transition region.
* All plates are printed flat, so the in-plane FEA loads run along the extrusion lines.

## Fits and tolerances (built into the CAD, `TOL` in `laalib/cadparts.py`)

| Interface | Nominal | CAD clearance (on diameter) | Fit |
|---|---|---|---|
| 608 bearing seat | 22.0 | +0.10 | light press; ream if tight |
| F8-16M thrust seat | 16.0 | +0.10 | light press |
| 8 mm stub pin in forearm plate | 8.0 | +0.15 | slip |
| 6 mm actuator pins | 6.0 | +0.30 | running clearance |
| housing bore / nut carrier | 24.0 / 23.6 | 0.4 total | sliding; grease lightly |
| keyway slot / carrier key | 6.4 / 6.0 | 0.4 | sliding, anti-rotation |
| Al tube in carrier / rod end | 12.0 | +0.20 | glue (epoxy) + M4 cross-bolt in the rod end |
| bronze bushing in cap | 18.0 | +0.10 | press |
| tube in bushing | 12.0 | +0.10 (bushing ID) | running |
| M3 heat-set inserts | 4.0 hole | per insert maker | |

* **Calibrate first:** check your printer with a 22 mm test ring before printing plates. Most printers print holes 0.1–0.2 mm undersize.
* **Lead screw length:** cut it to `screw_mm` in `data/actuators.csv`: 88 / 118 / 158 mm for LA-50 / 80 / 120, measured from the motor face.
* **Tube length:** cut it to `tube_mm`: 86 / 116 / 156 mm.
