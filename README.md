# Linear-Actuator Robot Arm

A desktop robotic arm whose shoulder and elbow are driven by **custom, 3D-printable lead-screw linear actuators**. The repository has two sections:
1. **Modular linear actuator:** a parametric family (LA-50 / LA-80 / LA-120) with its own analysis, CAD and test-bench firmware.
2. **Complete arm:** base rotation, shoulder, upper arm, elbow, forearm, wrist roll and gripper, controlled by an Arduino Uno with a CNC Shield.

> **Status:** design and analysis. Not yet built or tested. Performance figures are analytical estimates from typical component data. The FEA and interference checks are simulations that were actually run; none of it is measured.

![Arm demo](animations/arm_demo.gif)

| Ready pose | Full reach | Exploded | Actuator |
|---|---|---|---|
| ![](renders/arm_ready.png) | ![](renders/arm_full_reach.png) | ![](renders/arm_exploded.png) | ![](animations/actuator_stroke.gif) |

## Specifications (estimates)

| Item | Value |
|---|---|
| Reach | 454 mm to the finger pads from the base axis (L1 200, L2 170, L3 100); shoulder 118 mm above the plate |
| Joints | base ±160° (hard stop about ±172°), shoulder 10–95°, elbow −140 to −30° plus a coupled workspace limit, wrist roll 180°, gripper |
| Actuators | 2 × LA-80: 80 mm stroke, 6.7 mm/s, 99 N push/pull (SF 2), self-locking T8×2 screw, 5 µm resolution |
| Payload | **300 g rated** (MG996R gripper, tipping margin ≥ 2). The actuators alone could carry ≥ 0.8 kg anywhere in the workspace |
| Stability | tipping safety factor 2.1 at full reach with 300 g, unclamped (0.5 kg steel ballast in the base) |
| Controller | Arduino Uno + CNC Shield V3 (3 × A4988, half step), MG90S wrist roll, MG996R gripper, 2 joysticks, E-stop |
| Power | 12 V 5 A; 0.5 A idle, about 2 A in a coordinated move |
| Cost | about **$287 CAD** total (one actuator about $45) |
| Printed | 588 g arm structure + 88 g per actuator (PETG for loaded parts, PLA for the base and enclosures); all parts ≤ 250 mm |

## Design highlights
* **Integrated-screw NEMA 17 actuators:**
  * no shaft coupling;
  * a thrust bearing takes the load;
  * the double-keyed nut carrier (anti-rotation + switch tab) drives an aluminium tube in a bronze bushing;
  * NC limit switches at both ends;
  * a module comes off the arm by pulling two pins.
* **Synthesized mounts:**
  * actuator lengths are monotonic over each joint range (no toggle positions);
  * moment arms are largest where the gravity torque is largest.
* **Exact clearance model:**
  * both actuators share the mid-plane, so their outlines are checked in 2-D;
  * the 3-D check found **0 interferences in 51 cases** (`tools/validate.py`).
* **Coupled workspace limit:**
  * the firmware refuses poses that would put the gripper into the base;
  * moves are re-routed when a straight joint path would cut the limit.
* **Firmware math is tested on the host:** `arm_math.h` (lengths, closed-form inverses, IK, limits) is compiled with g++ in pytest and compared with the Python model.

## Repository map

| Path | Contents |
|---|---|
| `laalib/` | parametric source: `actuator.py`, `kinematics.py`, `cadparts.py` (CadQuery), `assembly.py`, `analysis.py`, `bom.py`, `wiring.py`, `build.py` |
| `cad/actuator/{common,LA-50,LA-80,LA-120}/{stl,step}` | actuator parts per variant |
| `cad/arm/{stl,step}` | arm parts |
| `cad/assemblies/` | actuators retracted / extended, arm poses, `subassemblies/` (base, shoulder, elbow, gripper), HTML 3-D viewers |
| `cad/exploded/`, `cad/step/assemblies/` | exploded STLs, STEP assemblies |
| `renders/`, `sections/`, `animations/`, `drawings/` | images, cross-sections, GIFs, dimensioned drawings |
| `charts/`, `data/` | analysis charts and datasets |
| `simulations/` | FEA script, assumptions, results |
| `firmware/actuator_test/`, `firmware/arm_controller/` | independent bench firmware; complete arm firmware ([README](firmware/README.md)) |
| `electronics/` | wiring and power diagrams, pin table ([README](electronics/README.md)) |
| `bom/` | separate actuator and arm BOMs, MD + CSV ([README](bom/README.md)) |
| `docs/` | [engineering report](docs/engineering-report.md) · [assembly](docs/assembly-guide.md) · [printing and tolerances](docs/printing.md) · [calibration](docs/calibration.md) · [testing](docs/testing-guide.md) · [safety](docs/safety.md) |

## Build, validate, test
```bash
pip install -r requirements.txt
python tools/build.py                                  # all CAD, renders, charts, BOMs (about 3 min)
python tools/validate.py                               # interference check (about 7 min)
python simulations/scripts/fea_upper_arm_plate.py      # FEA
pytest -q
arduino-cli compile --fqbn arduino:avr:uno firmware/arm_controller
arduino-cli compile --fqbn arduino:avr:uno firmware/actuator_test
```

## Charts

| | |
|---|---|
| ![](charts/lead_pitch_vs_speed.png) | ![](charts/motor_torque_vs_force.png) |
| ![](charts/actuator_position_vs_joint_angle.png) | ![](charts/arm_extension_vs_payload.png) |
| ![](charts/joint_angle_vs_actuator_force.png) | ![](charts/base_stability_vs_reach.png) |
| ![](charts/power_consumption.png) | ![](simulations/results/fea_upper_arm_plate.png) |

## Limitations
* Nothing has been built or measured. Friction, motor curves, masses and servo torque are assumed.
* Open-loop steppers: missed steps are detected only at homing.
* The actuators are deliberately slow (6.7 mm/s).
* Wrist roll only.
* The FEA is a 2-D plane-stress model of one part.

See the [engineering report](docs/engineering-report.md) for the details, FMEA and future work.

## License
MIT
