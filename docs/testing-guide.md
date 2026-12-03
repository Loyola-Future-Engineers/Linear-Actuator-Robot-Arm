# Testing guide

Nothing in this repository has been physically tested yet. The procedures below produce **measured** data. Record the results in `data/measured/` and label them as measured, kept separate from the analytical predictions.

## Software checks (done)

| Check | Command | Result |
|---|---|---|
| Unit tests (analysis, kinematics, CAD, host-compiled firmware math) | `pytest -q` | see README |
| Interference: 3 actuator variants × 3 extensions, arm over the allowed pose grid + base yaw extremes | `python tools/validate.py` | `data/interference.json` |
| Firmware compiles for the Uno | `arduino-cli compile --fqbn arduino:avr:uno firmware/arm_controller` (and `firmware/actuator_test`) | compiles |
| FEA of the upper-arm plate | `python simulations/scripts/fea_upper_arm_plate.py` | `simulations/results/` |

## Section 1: actuator bench tests (`firmware/actuator_test`)

1. **Free running:** `stroke 80`, `home`, then `go 78` and `go 2` repeatedly. It must be quiet, with no binding over the full stroke. Check that the carrier key does not rattle.
2. **Speed:** `cycle 10` at the default 6.67 mm/s. The reported mean speed should be within 3 % of the setting; acceleration ramps reduce it slightly.
3. **Lost steps / repeatability:** `cycle 50`. A `home_error_steps` of 0 to ±2 (±0.01 mm) means no steps were lost. Repeat at `speed 10` to find the speed margin.
4. **Force (optional load cell):** mount the actuator against an S-type load cell in a rigid frame. Run `tare` and `cal <grams>` with a known weight, then `stall 2`. The peak force before missed steps is the measured pull-out force. **Prediction:** 2 × 98.9 = 198 N at 60 rpm without the safety factor. Expect less if the screw is dry or misaligned.
5. **Back-driving:** with the driver disabled (`off`), push the rod by hand with about 50 N. A T8×2 screw should not back-drive (predicted self-locking).
6. **Thermal:** run `cycle 200` and check that the motor case stays below 60 °C and the housing flange stays cool.

## Section 2: arm tests (`firmware/arm_controller`)

1. **Limits:** before connecting motors, check that every limit switch reads HIGH when pressed (`status`). Then test homing with the motors connected and the arm supported.
2. **Joint accuracy:** visit 5 poses with `j t1 t2 yaw` and measure the angles with a digital level (calibration step 5). Record the error.
3. **Workspace limit:** command poses just inside and just outside the coupled limit (for example `j 20 -50 0`, allowed; `j 20 -70 0`, rejected).
4. **Payload:** at full reach (`go 370 118 0`, wrist at shoulder height), hang 50 g, 100 g, 150 g, then 200 g from the gripper. Move between `j 10 -30 0` and `j 30 -50 0` and check homing error afterwards. **Prediction:** the actuators carry over 0.9 kg; the gripper friction limit is about 0.23 kg.
5. **Stability:** unclamped, at full reach over the flat edge with 200 g. Predicted tipping safety factor is 2.3. Push down on the gripper with a spring scale until the base lifts, and record the force.
6. **E-stop:** press it during a coordinated move. All three motors must stop at once, the arm must hold position, and `status` must show estop 1.
7. **Current:** measure the 12 V supply current in each state and compare with `charts/power_consumption.png`.
