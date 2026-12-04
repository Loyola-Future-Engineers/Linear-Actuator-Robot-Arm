# Safety

* **E-stop:**
  * a latching red mushroom on the base tray front;
  * pole 1 cuts the 12 V feed to all three stepper drivers (hardware, independent of the code);
  * pole 2 opens the A5 sense loop, so the firmware stops the planner and clears `homed`;
  * the arm stays where it stopped because the T8×2 screws are self-locking, so it does not drop;
  * after a reset, `reset` and `home` are required.
* **Pinch points:**
  * the actuator pins (G1, P1, G2, P2) and the space between the plates close up as the joints fold;
  * keep fingers out of the arm's envelope while it is powered;
  * the actuators can push about 100 N, enough to hurt a finger trapped near a pivot.
* **Limits:** soft joint limits plus the coupled workspace limit (firmware), limit switches at both ends of every actuator (a trip outside homing stops everything) and mechanical end stops (actuator travel ends, base ±172° lug).
* **Electrical:**
  * a 5 A fuse after the 12 V input;
  * servos are powered from a separate buck converter, not the Uno regulator;
  * never connect or disconnect a stepper while its driver is powered, because that destroys the A4988.
* **Thermal:** stepper cases can reach 60 °C. Loaded parts are PETG. Use `off` (disable drivers) when idle; the screws hold the pose.
* **Payload:** rated 300 g (see the engineering report). Keep the 0.5 kg ballast fitted in the base. Do not lift heavy, sharp or hot objects. Clamp the base to the table for anything above the rated payload or for fast base moves.
* **Supervision:** this is an educational desktop robot, not a certified machine. Use it supervised, at a clear desk.
