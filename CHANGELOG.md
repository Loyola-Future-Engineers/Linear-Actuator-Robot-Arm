# Changelog

## 0.1.0 (2026-12-03)
* Section 1: parametric LA-50 / LA-80 / LA-120 lead-screw actuators (NEMA 17 with integrated T8x2 screw), analysis, CAD, test firmware.
* Section 2: 3-DOF arm (shoulder and elbow by LA-80 actuators, belt-driven base) with servo wrist roll and geared gripper.
* Actuator mounts synthesized for force and workspace; exact 2-D actuator clearance model; coupled workspace limit in firmware.
* 2-D plane-stress FEA of the upper-arm plate (scikit-fem); interference check over an allowed pose grid.
* Uno + CNC Shield firmware with homing, limits, coordinated moves, IK and joystick control; host-tested `arm_math.h`.
