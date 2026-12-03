# Calibration

1. **Driver current.** With the motors disconnected, set the A4988 Vref to I × 8 × R_sense. With 0.068 Ω sense resistors that is 0.44 V for 0.8 A (actuators) and 0.54 V for 1.0 A (base). Fit heatsinks.
2. **Microstepping.** Fit only the MS1 jumper under each driver (half step). The firmware assumes 200 steps/mm for the actuators and 14.83 steps/° for the base.
3. **Actuator zero.** On the bench (`firmware/actuator_test`), run `home`, then `go 40`. Measure pin-to-pin with calipers; it should be 189 + 40 = 229 mm for an LA-80. If the result is off, adjust `L_RETRACTED` in `arm_math.h` (and `L_CAP` / `TUBE_OUT` in the Python model) by the measured difference.
4. **Steps per mm.** Run `go 5`, then `go 75`, and measure the rod travel: it should be 70.0 mm. A different value means the lead is not 2 mm (check the screw) or the microstep jumpers are wrong.
5. **Joint angle check.** In the arm, `home` and then `j 45 -80 0`. Measure the upper-arm angle with a digital level (expect 45° ± 1°) and the forearm angle relative to the upper arm (−80°). Residual errors come from pin-hole positions in the printed plates. Correct them by trimming G1 / P1 / G2 / P2 in `arm_math.h` and `laalib/kinematics.py` together. `tests/test_firmware_math.py` checks that the two still agree.
6. **Base home.** Set the cam so the switch changes state exactly at yaw 0 with the arm pointing forward (over the tray's front face).
7. **Servos.** Find the gripper-closed angle that just grips a 20 mm block without stalling the servo, and set it in `grip.write(...)` (default 130). Centre the wrist roll at 90.
8. **Workspace limit.** Jog slowly toward the base at several shoulder angles. The firmware must reject moves before the gripper gets within about 35 mm of the turntable. Never edit `T2LIM` by hand; regenerate it with `laalib.kinematics.t2_min_table()`.
