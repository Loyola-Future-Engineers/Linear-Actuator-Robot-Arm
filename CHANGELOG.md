# Changelog

## 0.2.0 (2026-12-03)
* **Gripper:** an MG996R now drives the left finger gear directly (coaxial), and the right finger follows through the mesh; new palm with servo standoffs. Fixed a gear-phase bug that had rotated the whole right finger. Rated payload goes from 150 g to **300 g**.
* **Stability:** a 0.5 kg steel ballast box in the base tray keeps the tipping safety factor at 2.1 at full reach with 300 g.
* **Kinematics:** L3 corrected to 100 mm (wrist to finger-pad centre; 85 mm understated the CAD). Workspace table regenerated, and the firmware constants and tests updated.
* **Firmware:** synchronized accelerations (`syncAccels`), so coordinated moves start and stop together; gripper angles are named constants.
* **Electronics:** 5 A servo buck converter; power budget includes the gripper holding current.
* Documentation wording pass.

## 0.1.0 (2026-12-03)
* Section 1: parametric LA-50 / LA-80 / LA-120 lead-screw actuators (NEMA 17 with integrated T8x2 screw), analysis, CAD, test firmware.
* Section 2: 3-DOF arm (shoulder and elbow by LA-80 actuators, belt-driven base) with servo wrist roll and geared gripper.
* Actuator mounts synthesized for force and workspace; exact 2-D actuator clearance model; coupled workspace limit in firmware.
* 2-D plane-stress FEA of the upper-arm plate (scikit-fem); interference check over an allowed pose grid.
* Uno + CNC Shield firmware with homing, limits, coordinated moves, IK and joystick control; host-tested `arm_math.h`.
