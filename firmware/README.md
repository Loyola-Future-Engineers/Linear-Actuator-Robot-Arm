# Firmware

| Sketch | Purpose |
|---|---|
| `actuator_test/` | Stand-alone bench firmware for one actuator: homing, jog, go to a position, cycle test with a lost-step report, optional HX711 load-cell force and stall test |
| `arm_controller/` | Complete arm: homing, joint limits, coupled workspace limit, coordinated moves, IK, joystick, gripper and wrist servos, E-stop |

## Install
```bash
arduino-cli core install arduino:avr
arduino-cli lib install AccelStepper Servo
arduino-cli compile --fqbn arduino:avr:uno firmware/arm_controller
arduino-cli upload  --fqbn arduino:avr:uno -p /dev/ttyACM0 firmware/arm_controller
```

## Arm commands (Serial 115200, newline-terminated)
| Command | Action |
|---|---|
| `home` | elbow first (straightens the forearm), then shoulder, then base (cam switch) |
| `j t1 t2 yaw` | joint move (deg); rejected outside the joint or workspace limits |
| `go x z yaw` | IK move of the wrist point (mm, arm plane) |
| `grip 0..1`, `roll deg` | gripper / wrist roll |
| `status`, `off`, `reset`, `demo` | state, disable steppers, clear E-stop, demo path |

**Joysticks:**
* J1: X = base yaw rate, Y = wrist roll.
* J2: X = reach, Y = height. These are Cartesian moves of the wrist point solved by IK, so the wrist travels in straight lines.
* The button toggles the gripper.

## Kinematics header
`arm_controller/arm_math.h` is plain C++ with no Arduino dependencies. `tests/test_firmware_math.py` compiles it with g++ and checks that:
* the lengths, closed-form inverses and IK match the Python model to 1e-6;
* the firmware's piecewise workspace table never accepts a pose the Python model rejects;
* the constants, including the `T2LIM` table, equal the Python values.

## Coordinated motion
* Moves are joint-interpolated. Per-axis speeds (`syncSpeeds`) and accelerations (`syncAccels`, v0.2) are scaled so every axis has the same ramp time. All three axes therefore start, cruise and stop together, and the motion follows a straight line in joint space.
* Every move is first sampled at 8 intermediate poses. If the straight joint path would cut the coupled limit, the move is split: the elbow unfolds first, then the shoulder moves.
