// Linear-actuator robot arm - Arduino Uno + CNC Shield V3 (3 x A4988, half step).
//   X = shoulder actuator, Y = elbow actuator, Z = base rotation.  Servos: wrist roll D12 (MG90S), gripper D13 (MG996R).
//   Joysticks: A0 base yaw rate, A1 reach (wrist x), A2 height (wrist z), A3 wrist roll.  A4 gripper button.
//   A5 E-stop sense (NC loop to GND: HIGH = tripped).  Endstops (NC, to GND): D9 shoulder, D10 elbow, D11 base cam.
//   The E-stop also cuts the 12 V motor supply in hardware; this sense input only stops the planner.
// Serial 115200: "home", "go x z yaw", "j t1 t2 yaw", "grip 0..1", "roll deg", "status", "off" (disable steppers),
// "demo".  All moves are checked against the joint limits AND the coupled workspace limit (arm_math.h).
#include <AccelStepper.h>
#include <Servo.h>
#include "arm_math.h"

const uint8_t X_STEP = 2, Y_STEP = 3, Z_STEP = 4, X_DIR = 5, Y_DIR = 6, Z_DIR = 7, EN = 8;
const uint8_t LIM_SH = 9, LIM_EL = 10, LIM_BASE = 11, SERVO_ROLL = 12, SERVO_GRIP = 13;
const uint8_t JOY_YAW = A0, JOY_X = A1, JOY_Z = A2, JOY_ROLL = A3, BTN_GRIP = A4, ESTOP = A5;

AccelStepper sh(AccelStepper::DRIVER, X_STEP, X_DIR), el(AccelStepper::DRIVER, Y_STEP, Y_DIR), bs(AccelStepper::DRIVER, Z_STEP, Z_DIR);
Servo roll, grip;

const double V_ACT = 1333.0, A_ACT = 3000.0;          // steps/s (6.7 mm/s), steps/s^2
const double V_BASE = 30.0 * arm::BASE_STEPS_PER_DEG, A_BASE = 60.0 * arm::BASE_STEPS_PER_DEG;
const int DEADBAND = 60;
const int GRIP_OPEN = 20, GRIP_CLOSED = 120;          // MG996R angles; set GRIP_CLOSED so the pads just meet (calibration step 7)
bool homed = false, estop = false, gripClosed = false;
double t1 = 0, t2 = 0, yaw = 0, wx = 0, wz = 0, rollDeg = 90;
unsigned long lastJoy = 0;

bool limitHit(uint8_t pin) { return digitalRead(pin) == HIGH; }       // NC switch to GND, pull-up: open = HIGH = hit

void stopAll() { sh.stop(); el.stop(); bs.stop(); sh.setCurrentPosition(sh.currentPosition()); el.setCurrentPosition(el.currentPosition()); bs.setCurrentPosition(bs.currentPosition()); }

bool homeAxis(AccelStepper &m, uint8_t pin, long dir, double v) {
  m.setMaxSpeed(v); m.move(dir * 2000000L);
  unsigned long t0 = millis();
  while (!limitHit(pin)) {
    m.run();
    if (digitalRead(ESTOP) == HIGH || millis() - t0 > 30000UL) { m.stop(); return false; }
  }
  m.setCurrentPosition(0);
  m.move(-dir * 200); while (m.distanceToGo()) m.run();             // back off 1 mm / 13 deg-steps
  m.setMaxSpeed(v / 4); m.move(dir * 4000);
  while (!limitHit(pin)) m.run();
  m.setCurrentPosition(0);
  return true;
}

bool home() {
  digitalWrite(EN, LOW);
  // elbow first: retracting straightens the forearm (t2 -> -24.5), which only ever moves INTO the allowed region;
  // then the shoulder retracts (t1 -> 7.2) with the forearm straight - also inside the allowed region.
  if (!homeAxis(el, LIM_EL, -1, 600)) return false;
  if (!homeAxis(sh, LIM_SH, -1, 600)) return false;
  // base: the cam presses the switch for yaw < 0; rotate toward the edge from whichever side we are on
  long dir = limitHit(LIM_BASE) ? 1 : -1;
  bs.setMaxSpeed(V_BASE / 3); bs.move(dir * 2000000L);
  while (limitHit(LIM_BASE) == (dir > 0)) { bs.run(); if (digitalRead(ESTOP) == HIGH) return false; }
  bs.setCurrentPosition(0);
  homed = true;
  t1 = arm::shoulderFromSteps(0); t2 = arm::elbowFromSteps(0); yaw = 0;
  return true;
}

bool moveJoints(double a1, double a2, double ay, bool wait) {
  if (!homed || estop) return false;
  if (!arm::poseAllowed(a1, a2) || ay < arm::YAW_MIN || ay > arm::YAW_MAX) return false;
  long tgt[3] = {arm::shoulderSteps(a1), arm::elbowSteps(a2), lround(ay * arm::BASE_STEPS_PER_DEG)};
  if (!arm::stepsInStroke(tgt[0]) || !arm::stepsInStroke(tgt[1])) return false;
  // the straight joint-space path between two allowed poses can cut the coupled limit: go via intermediate poses
  const int N = 8;
  for (int k = 1; k <= N; k++) {
    double b1 = t1 + (a1 - t1) * k / N, b2 = t2 + (a2 - t2) * k / N;
    if (!arm::poseAllowed(b1, b2)) {          // fold the elbow out (t2 up) first, then move the shoulder
      if (t2 < a2) return moveJoints(t1, a2, yaw, true) && moveJoints(a1, a2, ay, wait);
      return moveJoints(a1, t2, yaw, true) && moveJoints(a1, a2, ay, wait);
    }
  }
  long d[3] = {tgt[0] - sh.currentPosition(), tgt[1] - el.currentPosition(), tgt[2] - bs.currentPosition()};
  double vmax[3] = {V_ACT, V_ACT, V_BASE}, v[3];
  arm::syncSpeeds(d, vmax, v);
  double amax[3] = {A_ACT, A_ACT, A_BASE}, acc[3];
  arm::syncAccels(v, amax, acc);
  sh.setMaxSpeed(max(v[0], 1.0)); el.setMaxSpeed(max(v[1], 1.0)); bs.setMaxSpeed(max(v[2], 1.0));
  sh.setAcceleration(max(acc[0], 10.0)); el.setAcceleration(max(acc[1], 10.0)); bs.setAcceleration(max(acc[2], 10.0));
  sh.moveTo(tgt[0]); el.moveTo(tgt[1]); bs.moveTo(tgt[2]);
  t1 = a1; t2 = a2; yaw = ay;
  if (wait) while (sh.distanceToGo() || el.distanceToGo() || bs.distanceToGo()) { if (!service()) return false; }
  return true;
}

bool service() {   // run steppers + safety; false if stopped
  if (digitalRead(ESTOP) == HIGH) { if (!estop) { stopAll(); Serial.println(F("E-STOP")); } estop = true; homed = false; return false; }
  if (limitHit(LIM_SH) && sh.currentPosition() > 400) { stopAll(); Serial.println(F("FAULT shoulder extend limit")); homed = false; return false; }
  if (limitHit(LIM_EL) && el.currentPosition() > 400) { stopAll(); Serial.println(F("FAULT elbow extend limit")); homed = false; return false; }
  sh.run(); el.run(); bs.run();
  return true;
}

int axis(uint8_t pin) { int v = analogRead(pin) - 512; return abs(v) < DEADBAND ? 0 : v; }

void joystick() {
  if (millis() - lastJoy < 40 || !homed || estop) return;
  lastJoy = millis();
  int jy = axis(JOY_YAW), jx = axis(JOY_X), jz = axis(JOY_Z), jr = axis(JOY_ROLL);
  if (jr) { rollDeg = constrain(rollDeg + jr / 512.0 * 3.0, 0, 180); roll.write((int)rollDeg); }
  if (!jy && !jx && !jz) return;
  if (sh.distanceToGo() || el.distanceToGo() || bs.distanceToGo()) return;
  arm::forward(t1, t2, wx, wz);
  double nx = wx + jx / 512.0 * 0.25, nz = wz + jz / 512.0 * 0.25, ny = constrain(yaw + jy / 512.0 * 1.2, arm::YAW_MIN, arm::YAW_MAX);
  double a1, a2;
  if (arm::ik(nx, nz, a1, a2)) moveJoints(a1, a2, ny, false);
  else moveJoints(t1, t2, ny, false);            // at the workspace edge: still allow base rotation
}

void command(String s) {
  s.trim();
  if (s == "home") { Serial.println(home() ? F("homed") : F("home FAILED")); return; }
  if (s == "status") {
    arm::forward(t1, t2, wx, wz);
    Serial.print(F("homed ")); Serial.print(homed); Serial.print(F(" estop ")); Serial.print(estop);
    Serial.print(F(" t1 ")); Serial.print(t1, 2); Serial.print(F(" t2 ")); Serial.print(t2, 2); Serial.print(F(" yaw ")); Serial.print(yaw, 1);
    Serial.print(F(" wrist ")); Serial.print(wx, 1); Serial.print(','); Serial.println(wz, 1);
    return;
  }
  if (s == "off") { digitalWrite(EN, HIGH); Serial.println(F("steppers disabled (T8x2 screws are self-locking; base is free)")); return; }
  if (s == "reset") { if (digitalRead(ESTOP) == LOW) { estop = false; Serial.println(F("reset - home again")); } return; }
  if (s.startsWith("grip ")) { double g = constrain(s.substring(5).toFloat(), 0, 1); grip.write((int)(GRIP_OPEN + (GRIP_CLOSED - GRIP_OPEN) * g)); return; }
  if (s.startsWith("roll ")) { rollDeg = constrain(s.substring(5).toFloat(), 0, 180); roll.write((int)rollDeg); return; }
  double a = 0, b = 0, c = 0;
  if (s.startsWith("go ") || s.startsWith("j ")) {
    int i0 = s.indexOf(' '), i1 = s.indexOf(' ', i0 + 1), i2 = s.indexOf(' ', i1 + 1);
    a = s.substring(i0 + 1, i1).toFloat(); b = s.substring(i1 + 1, i2).toFloat(); c = s.substring(i2 + 1).toFloat();
    bool ok;
    if (s[0] == 'g') { double a1, a2; ok = arm::ik(a, b, a1, a2) && moveJoints(a1, a2, c, true); }
    else ok = moveJoints(a, b, c, true);
    Serial.println(ok ? F("ok") : F("REJECTED (limits / workspace / not homed)"));
    return;
  }
  if (s == "demo") {
    const double P[][3] = {{60, -90, 0}, {30, -60, 45}, {20, -40, 90}, {70, -120, 0}, {45, -80, -60}, {60, -90, 0}};
    for (auto &p : P) if (!moveJoints(p[0], p[1], p[2], true)) break;
    return;
  }
  Serial.println(F("? home | go x z yaw | j t1 t2 yaw | grip 0..1 | roll deg | status | off | reset | demo"));
}

void setup() {
  Serial.begin(115200);
  pinMode(EN, OUTPUT); digitalWrite(EN, HIGH);
  const uint8_t inputs[] = {LIM_SH, LIM_EL, LIM_BASE, BTN_GRIP, ESTOP};
  for (uint8_t p : inputs) pinMode(p, INPUT_PULLUP);
  sh.setMaxSpeed(V_ACT); sh.setAcceleration(A_ACT); el.setMaxSpeed(V_ACT); el.setAcceleration(A_ACT);
  bs.setMaxSpeed(V_BASE); bs.setAcceleration(A_BASE);
  roll.attach(SERVO_ROLL); grip.attach(SERVO_GRIP); roll.write(90); grip.write(GRIP_OPEN);
  Serial.println(F("linear-actuator arm: send 'home'"));
}

void loop() {
  static String line;
  while (Serial.available()) { char c = Serial.read(); if (c == '\n') { command(line); line = ""; } else line += c; }
  static bool lastBtn = HIGH;
  bool b = digitalRead(BTN_GRIP);
  if (b == LOW && lastBtn == HIGH) { gripClosed = !gripClosed; grip.write(gripClosed ? GRIP_CLOSED : GRIP_OPEN); delay(20); }
  lastBtn = b;
  joystick();
  service();
}
