# Electronics

![Arm wiring](wiring/arm_wiring.png)

## Controller choice
An **Arduino Uno** (the project default) with a **CNC Shield V3** and three A4988 drivers. Three step/dir axes, endstop inputs and spare
headers (D12, D13, A0 to A5) cover every function, so no other board is needed. The total step rate is kept to about 3 kHz by half-stepping.

## Pin table (firmware/arm_controller)
| Uno pin | CNC-shield label | Function |
|---|---|---|
| D2 / D5 | X step / dir | shoulder actuator (A4988 on the CNC shield) |
| D3 / D6 | Y step / dir | elbow actuator |
| D4 / D7 | Z step / dir | base NEMA 17 |
| D8 | EN (active LOW) | all three drivers |
| D9 | X limit | shoulder retract + extend switches, NC in series |
| D10 | Y limit | elbow retract + extend switches, NC in series |
| D11 | Z limit | base home cam switch (pressed for yaw < 0) |
| D12 | SpnEn header | wrist-roll servo signal |
| D13 | SpnDir header | gripper servo signal |
| A0 | Abort header | joystick 1 X: base yaw rate |
| A1 | Hold header | joystick 2 X: reach (wrist x) |
| A2 | Resume header | joystick 2 Y: height (wrist z) |
| A3 | CoolEn header | joystick 1 Y: wrist roll |
| A4 | SDA header | gripper toggle button (to GND) |
| A5 | SCL header | E-stop sense loop (NC to GND; HIGH = tripped) |

## Power
* 12 V 5 A supply → 5 A fuse → rocker switch → E-stop pole 1 → CNC shield VMOT. The Uno runs from VIN before the E-stop, so it keeps
  reporting state after a stop.
* A 12 → 5 V **5 A** buck powers both servos: the MG996R gripper stalls at about 2.5 A and the MG90S wrist at about 0.7 A. Its ground is common with the Uno.
* Estimated currents: see `charts/power_consumption.png`. The worst case (3 steppers moving plus both servos stalled) is about 2.4 A at 12 V.

## Feedback
* Each actuator has two NC microswitches (retract = home, extend = over-travel), wired in series to one input, so a broken wire reads as tripped (fail-safe).
* The base has a cam switch whose state flips at yaw 0, so homing direction is always known.
* Position comes from step counting referenced at the home switches. The T8x2 screws are self-locking, so position is kept with the drivers off.
  Joint angles follow exactly from actuator lengths (closed-form law of cosines in `arm_math.h`).
* No joint encoders, so missed steps are not detected while moving. They are detected at the next homing; the bench firmware reports the
  homing error. Possible upgrade: AS5600 magnetic encoders on the shoulder and elbow stub pins (I2C on A4/A5, which would move the
  gripper button and E-stop sense to other pins).

## Actuator test bench
![Test wiring](wiring/actuator_test_wiring.png)
