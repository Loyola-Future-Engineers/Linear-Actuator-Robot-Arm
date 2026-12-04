# Assembly guide

The actuators are self-contained modules: build and test them on the bench (Section 1) before fitting them to the arm (Section 2). Each module comes off the arm by pulling two 6 mm pins, so a failed actuator can be swapped without dismantling anything else.

## Section 1: linear actuator (LA-80; LA-50 and LA-120 are identical except for the housing, screw and tube lengths)

| Step | Image | Work |
|---|---|---|
| 1 | ![](images/assembly/actuator_step1.png) | Bolt the rear clevis to the back of the NEMA 17 with 4 × M3 × 10, using the motor's rear threaded holes. |
| 2 | ![](images/assembly/actuator_step2.png) | Press the F8-16M thrust bearing into the motor plate. Slide the plate over the screw and bolt it to the motor face with 4 × M3 × 8, countersunk. The screw's shoulder bears on the thrust bearing. |
| 3 | ![](images/assembly/actuator_step3.png) | Fit the brass nut into the carrier recess (4 × M3 × 12 into heat-set inserts). Thread the carrier onto the screw with the key up. Slide on the housing so the key enters the top slot and the switch tab enters the side slot. Bolt the housing flange to the motor plate (4 × M3 × 16). Clip the two microswitches into their pockets; the levers reach into the tab slot. |
| 4 | ![](images/assembly/actuator_step4.png) | Press the bronze bushing into the front cap. Epoxy the aluminium tube into the carrier socket (8 mm deep). Slide the cap over the tube and bolt it to the housing flange. |
| 5 | ![](images/assembly/actuator_step5.png) | Push the rod-end clevis onto the tube, drill through at Ø4 and fit the M4 cross-bolt. Grease the screw, then run the bench test in [testing-guide.md](testing-guide.md). |

Wiring: put both switches in series, normally-closed, on one 2-pin lead (arm controller). On the test bench they can be wired separately (D9 and D10).

![Exploded actuator](../renders/actuator_exploded.png)

## Section 2: arm

| Step | Image | Work |
|---|---|---|
| 1 | ![](images/assembly/arm_step01.png) | Mount the Uno + CNC shield, buck converter, fuse and E-stop in the base tray. Screw the ballast box to the tray floor and fill it with 0.5 kg of steel washers or shot. Bolt the base plate to the tray (4 × M3 into the corner posts). |
| 2 | ![](images/assembly/arm_step02.png) | Hang the base NEMA 17 under the plate (4 × M3; shaft up through the hole) and fit the 20 T pulley 14 mm above the plate. Bolt the lazy susan's lower ring to the plate. |
| 3 | ![](images/assembly/arm_step03.png) | Glue the GT2 belt teeth-out round the turntable rim; clamp the joint with 2 × M3. Bolt the turntable to the lazy susan's upper ring with the centre M8 pivot bolt. Slide the motor (slotted holes) until the pulley meshes snugly with the belt. The turntable lug and the base-plate post form the ±172° hard stop. |
| 4 | ![](images/assembly/arm_step04.png) | Bolt both tower plates to the turntable (2 × M3 each) and press a 608 into each tower. |
| 5 | ![](images/assembly/arm_step05.png) | Press 608s into the upper-arm plates. Join the plates and towers with the two 8 mm shoulder stub pins (one per side, e-clip). The space between the plates is left clear for the actuators. |
| 6 | ![](images/assembly/arm_step06.png) | Fit the forearm plates outside the upper-arm plates on the 8 mm elbow stub pins. |
| 7 | ![](images/assembly/arm_step07.png) | Bolt the wrist bracket between the forearm plate ends and fit the wrist-roll MG90S. |
| 8 | ![](images/assembly/arm_step08.png) | Mount the gripper palm on the wrist-servo horn (2 × M2). Screw the MG996R upside down onto the four palm standoffs (M3) so its shaft drops through the palm. Press the left finger onto the shaft spline (horn screw) and fit the right finger on an M3 shoulder screw, meshing the gears with both fingers fully open. Stick on the TPU pads. |
| 9 | ![](images/assembly/arm_step09.png) | **Shoulder actuator:** pin the rear clevis to the tower at G1 (74 mm pin) and the rod end to the upper-arm plates at P1 (56 mm pin). |
| 10 | ![](images/assembly/arm_step12.png) | **Elbow actuator:** pin the rear clevis to the upper-arm plates at G2 (56 mm pin) and the rod end to the forearm lever at P2 (69 mm pin). Route the motor and switch leads along the plates to the base. |

Set the A4988 Vref (0.8 A/phase for the actuators, 1.0 A for the base) **before** connecting the motors, then follow [calibration.md](calibration.md).

| Base | Shoulder joint | Elbow joint | Gripper |
|---|---|---|---|
| ![](../renders/subassemblies/base_assembly.png) | ![](../renders/subassemblies/shoulder_joint.png) | ![](../renders/subassemblies/elbow_joint.png) | ![](../renders/subassemblies/gripper_assembly.png) |
