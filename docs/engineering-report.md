# Engineering report: linear-actuator robot arm

> **Status:** design and analysis only. Nothing has been built or physically tested. Every value below is labelled:
> * **analytical:** hand calculation coded in `laalib/`;
> * **numerical:** FEA or interference check that was actually run;
> * **assumed / typical:** component data, not measured.

## 1. Objectives and requirements
* Section 1: a reusable, parametric lead-screw linear actuator (several strokes), its analysis and independent test firmware.
* Section 2: a compact desktop arm with a stable base, rotating base, shoulder and elbow driven by these actuators, plus a wrist and gripper. Arduino Uno control with homing, limits, joystick, coordinated motion, E-stop and optional IK.
* Every printed part fits a 250 mm cube. Actuator modules are replaceable without rebuilding the robot (two pins each).

## 2. Section 1: modular linear actuator

### 2.1 Concept and rationale
* **Motor and screw:** a NEMA 17 (34 mm) with an **integrated T8×2 lead screw**. This removes the shaft coupling, the most common failure and misalignment point in hobby actuators, and shortens the module by about 25 mm. A coupled version (5 → 8 mm flexible coupling plus a separate screw) is possible by lengthening the motor plate; it is not modelled.
* **Thrust bearing:** an F8-16M in the motor plate takes the axial load, so the motor's own bearings carry none.
* **Nut carrier:** holds the brass nut, rides in the 24 mm housing bore and is keyed twice: a top key in a slot (anti-rotation) and a side tab that trips the limit switches.
* **Extension rod:** a 12×1 mm aluminium tube guided by a bronze bushing in the front cap. The tube rides over the screw, so the actuator is compact.
* **Mounting:** clevis mounts at both ends on 6 mm pins. They pin straight into the arm.
* **Variants:** LA-50 / LA-80 / LA-120 differ only in the housing, screw and tube lengths (`Actuator(stroke)`).

![Actuator section](../sections/actuator_section.png)

### 2.2 Performance (analytical, `laalib/actuator.py`, operating speed 200 rpm)

| | LA-50 | LA-80 | LA-120 |
|---|---|---|---|
| Stroke (mm) | 50 | 80 | 120 |
| Pin-to-pin retracted / extended (mm) | 159 / 209 | 189 / 269 | 229 / 349 |
| Extension speed (mm/s) | 6.7 | 6.7 | 6.7 |
| Continuous push = pull force, SF 2 (N) | 98.9 | 98.9 | 98.9 |
| Motor torque needed for 100 N (N·m) | 0.106 | 0.106 | 0.106 |
| Mechanical advantage (N per N·m) | 941 | 941 | 941 |
| Screw efficiency (μ = 0.20 assumed) | 0.30 | 0.30 | 0.30 |
| Self-locking | yes | yes | yes |
| Euler buckling, screw (N) | 4419 | 2486 | 1398 |
| Euler buckling, tube (N) | 48525 | 26671 | 14747 |
| Current from 12 V, moving / holding (A) | 0.55 / 0.38 | 0.55 / 0.38 | 0.55 / 0.38 |
| **Safe operating load (N)** | **98.9** | **98.9** | **98.9** |
| Resolution (µm per half step) | 5 | 5 | 5 |

**How the numbers are derived:**
* Efficiency: η = tan λ / tan(λ + φ′), with φ′ = atan(μ / cos 15°).
* Force: F = 2π η T / lead.
* The motor torque is a typical 12 V pull-out curve (assumed): flat to 150 rpm at 0.8 × 0.28 N·m, then falling.
* Push and pull forces are equal because the screw and nut are symmetric. The brass nut limit (250 N) and buckling ÷ 4 are not governing, so the motor torque at SF 2 sets the safe load.
* The T8×2 screw self-locks, so the arm holds its pose with the drivers off. The 4- and 8-mm leads would be faster but back-drive (chart below).

![Lead comparison](../charts/lead_pitch_vs_speed.png)
![Torque vs force](../charts/motor_torque_vs_force.png)

## 3. Section 2: robot arm

### 3.1 Architecture
* **Base:** a 240×240 base plate on a 45 mm tray that holds the electronics. The base NEMA 17 hangs under the plate, and its 20 T pulley drives a GT2 belt glued teeth-out round the 170 mm turntable rim (267 T, 13.35 : 1).
* **Turntable:** a 6 in lazy-susan bearing; ±160° soft limits and a lug/post hard stop at about ±172°.
* **Links:** a twin-plate construction for the upper arm (L1 = 200) and forearm (L2 = 170). Both actuators run in the arm's **mid-plane**: the shoulder actuator below the upper arm, the elbow actuator above it.
* **Joints:** the shoulder (pivot 118 mm above the plate) and elbow run on **stub pins** in 608 bearings, so the mid-plane stays free. The forearm plates sit *outside* the upper-arm plates, so they never sweep through the actuator pins.
* **Wrist and gripper:**
  * an MG90S wrist-roll servo inside the forearm end;
  * a gripper of two geared fingers (14 T, module 1). An MG996R stands upside down on the palm, and its output shaft drives the left finger gear directly; the right finger follows through the mesh, so the jaws close symmetrically;
  * L3 = 100 mm from the wrist point to the finger-pad centre (v0.2: corrected from 85 mm, which had understated the real CAD length).

### 3.2 Actuator mounting synthesis
The mounting points G1, P1, G2 and P2 come from a grid search (`synthesize_shoulder`, `synthesize_elbow` and a joint search):
* The actuator length must stay inside the stroke over the whole joint range, and must be **monotonic**. No toggle point means no singular, unfavourable configuration.
* The moment arm must be at least 12 mm everywhere.
* Score: the worst gravity-load force, plus the fraction of the joint grid that passes the clearance model.

Result:
* Shoulder moment arm: 75 / 55 / 17 mm at 10 / 50 / 95°. It is largest where the gravity torque is largest.
* Elbow moment arm: 25–44 mm.

![Position vs angle](../charts/actuator_position_vs_joint_angle.png)

**Interference strategy:**
1. *Actuator vs actuator and actuator vs turntable:* both actuators lie in one plane with cross-sections aligned to y. That makes an exact 2-D overlap test of their outlines possible (`actuator_gap`, shapely); 2 mm clearance is required.
2. *Tool vs base:* the wrist and gripper tip stay above 35 mm, and above 150 mm within 110 mm of the base axis.
3. Together these give `pose_allowed`. 68 % of the rectangular joint range is usable. The firmware gets a conservative piecewise table (`T2LIM`) that is tested never to accept a rejected pose.
4. A full 3-D mesh interference check (`tools/validate.py`, manifold3d booleans, 1 mm³ tolerance) covers 9 actuator cases and 42 arm poses (the allowed grid plus base-yaw extremes). **Result: 0 interferences in 51 cases** (numerical).
   * Intended contacts are allow-listed narrowly: each pin only with the parts it passes through; actuator internals only within the same actuator, because the screw is modelled as a plain rod inside the nut.

### 3.3 Payload: actuator force vs what the arm can lift (analytical, `laalib/analysis.py`)
**Model:**
* Gravity torques include every link and the actuators' own weight (estimated masses: upper arm 0.17 kg, forearm 0.11 kg, gripper 0.055 kg, each actuator 0.36 kg).
* Required actuator force = joint torque / moment arm, from virtual work: τ = F · dL/dθ.

**Results:**
* At the *worst-case horizontal* full-reach pose (θ1 = 10°, θ2 = −30°, pads 454 mm from the axis), the shoulder actuator needs only about 18 N for the bare arm.
* **Actuator-limited payload** is 0.81 kg minimum over the allowed workspace (median 1.33 kg; 1.16 kg at full reach). That is the arm's *structural / actuator* capacity.
* **Rated payload: 300 g** (v0.2; previously 150 g with an MG90S gripper). The MG996R gives 0.40 N·m usable (assumed: about 45 % of its stall torque at 5 V), which is 4.35 N of squeeze per finger at the 46 mm pad radius. Two TPU contacts at μ = 0.5 give about 4.35 N of hold (0.44 kg), a margin of 1.5 over 300 g. The base tipping margin (below) is the other constraint.
* Above about 0.45 kg the arm would need a clamped base and a stronger gripper; the actuators themselves still have margin.

![Payload](../charts/arm_extension_vs_payload.png)
![Force vs angle](../charts/joint_angle_vs_actuator_force.png)

### 3.4 Base stability (analytical)
* The arm points over the nearest flat edge (120 mm), unclamped, with a base mass of 1.95 kg (estimated). That includes 0.5 kg of steel ballast (M10 washers or shot) in a printed box inside the tray (v0.2).
* **Tipping safety factor at full reach: 2.1 with the rated 300 g** (2.7 with 200 g). Without the ballast it would be 1.6. Clamp slots are provided for heavier work.

![Stability](../charts/base_stability_vs_reach.png)

### 3.5 Base drive and speed
* 13.35 : 1 ratio, 14.83 half-steps/°, 30 °/s limit; output torque 3.6 N·m (assumed motor 0.40 N·m holding).
* Shoulder speed is 5 °/s near horizontal and 23 °/s near vertical (6.7 mm/s actuator). This is a slow, strong, non-backdrivable arm by design.

### 3.6 Power (estimated)
| State | 12 V current |
|---|---|
| idle (actuators disabled; screws self-lock) | 0.50 A |
| holding a pose (all energised) | 1.27 A |
| holding a pose with an object gripped | 1.65 A |
| coordinated move | 2.11 A |
| worst case (3 steppers + both servos stalled) | 3.32 A |

A 12 V 5 A supply with a 5 A fuse covers all states. ![Power](../charts/power_consumption.png)

## 4. Structural analysis

### 4.1 FEA: upper-arm plate (numerical, scikit-fem; assumptions in [`simulations/assumptions/fea_upper_arm_plate.md`](../simulations/assumptions/fea_upper_arm_plate.md))
* **Model:** 2-D plane stress, 8,000 nodes, PETG.
* **Load case (jam):** the tool is blocked at full reach and both actuators push or pull with their full 98.9 N; all four combinations were run.
* **Result:** max von Mises **4.5 MPa** (worst case: shoulder pull, elbow push), excluding the singular support elements. That is **SF 4.4** against a 20 MPa derated allowable. Max displacement 0.10 mm.
* This is a simplified 2-D model, not a 3-D analysis and not a test.

![FEA](../simulations/results/fea_upper_arm_plate.png)

### 4.2 Hand checks (analytical)
* **Pin bearing:** 49.5 N / (6 × 5 mm) = 1.7 MPa in a 5 mm plate.
* **8 mm steel stub pins:** cantilever about 12 mm at about 50 N gives roughly 12 MPa bending, negligible.
* **Nut carrier in the housing:** the anti-rotation key reacts the screw friction torque, T = F · lead / (2π η) ≈ 0.1 N·m. At 12 mm radius that is 9 N on the key, which is fine.

## 5. FMEA (qualitative)

| Failure | Effect | Detection / mitigation |
|---|---|---|
| Missed steps (overload, stall) | joint position wrong | SF 2 on motor torque; homing error reported; re-home. Optional AS5600 encoders as future work |
| Limit-switch wire break | could over-travel | NC switches in series fail safe (reads tripped); mechanical end of travel inside the actuator |
| Actuator jams at full force | plate overload | FEA jam case SF 4.4; drivers current-limited |
| Gripper slip | payload drops | 300 g rating (SF 1.5 on friction); TPU pads |
| Power loss / E-stop | motion stops | self-locking screws hold the pose; base stays put by belt friction |
| PLA creep near the motors | loss of preload / alignment | PETG for every loaded or warm part |
| Workspace-limit bug | gripper hits the base | firmware table tested against the Python model (no false accepts); mechanical clearance verified for allowed poses |

## 6. Limitations
* Nothing has been built or tested. Motor torque curves, friction (μ = 0.20), masses and servo torque are assumed.
* The lead screw is modelled as a plain 8 mm rod and the gripper teeth are simplified.
* Open-loop steppers: position is only verified at homing.
* Speed is modest (6.7 mm/s actuators); faster leads lose self-locking.
* Wrist roll only (no wrist pitch): the gripper follows the forearm angle.
* The FEA is 2-D in-plane only. Layer adhesion and out-of-plane loads are not analysed.

## 7. Future work
* AS5600 joint encoders for closed-loop position.
* A wrist-pitch servo.
* A stronger gripper servo.
* Measured actuator force and speed data from the bench firmware (`firmware/actuator_test`).
* An LA-120 elbow for a longer forearm.
