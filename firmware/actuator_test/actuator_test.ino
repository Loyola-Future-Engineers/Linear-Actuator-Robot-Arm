// Actuator test bench - one linear actuator (LA-50 / LA-80 / LA-120) on an Arduino Uno + CNC Shield V3 (X axis) or
// a single A4988.  Purpose: commission an actuator BEFORE it goes into the arm and collect MEASURED data
// (speed, repeatability / lost steps, optional force with an HX711 load cell).
//   X step D2, dir D5, enable D8 (CNC shield).  Retract switch D9, extend switch D10 (NC to GND, separate here).
//   Speed pot A0 (0..max), jog extend button A1, jog retract button A2 (to GND).  HX711: DT D12, SCK D13 (optional).
// Serial 115200:  stroke <mm> | home | go <mm> | speed <mm/s> | cycle <n> | load | tare | cal <grams> | stall <mm/s> | status | off
#include <AccelStepper.h>
#include <limits.h>

const uint8_t STEP = 2, DIR = 5, EN = 8, LIM_RET = 9, LIM_EXT = 10, POT = A0, JOG_EXT = A1, JOG_RET = A2, HX_DT = 12, HX_SCK = 13;
const float STEPS_PER_MM = 200.0;          // 200 steps/rev x 2 (half step) / 2 mm lead (T8x2)
float strokeMm = 80.0, speedMm = 6.67, accelMm = 15.0;
long hxOffset = 0; float hxScale = 420.0;   // counts per gram (set with "cal")
bool homed = false;
AccelStepper m(AccelStepper::DRIVER, STEP, DIR);

bool hit(uint8_t p) { return digitalRead(p) == HIGH; }

long hxRead() {                                       // bit-banged HX711, channel A gain 128
  unsigned long t0 = millis();
  while (digitalRead(HX_DT) == HIGH) if (millis() - t0 > 200) return LONG_MIN;
  long v = 0;
  for (int i = 0; i < 24; i++) { digitalWrite(HX_SCK, HIGH); delayMicroseconds(1); v = (v << 1) | digitalRead(HX_DT); digitalWrite(HX_SCK, LOW); delayMicroseconds(1); }
  digitalWrite(HX_SCK, HIGH); delayMicroseconds(1); digitalWrite(HX_SCK, LOW);
  if (v & 0x800000L) v |= 0xFF000000L;
  return v;
}
float loadN() { long r = hxRead(); return r == LONG_MIN ? NAN : (r - hxOffset) / hxScale * 9.81e-3; }

void setSpeed(float mmps) { speedMm = mmps; m.setMaxSpeed(mmps * STEPS_PER_MM); m.setAcceleration(accelMm * STEPS_PER_MM); }

bool home() {
  digitalWrite(EN, LOW);
  m.setMaxSpeed(3.0 * STEPS_PER_MM); m.move(-(long)((strokeMm + 10) * STEPS_PER_MM));
  while (!hit(LIM_RET)) { if (!m.run()) return false; }
  m.setCurrentPosition(0); m.runToNewPosition(200);
  m.setMaxSpeed(0.5 * STEPS_PER_MM); m.move(-400);
  while (!hit(LIM_RET)) { if (!m.run()) return false; }
  m.setCurrentPosition(0); setSpeed(speedMm); homed = true;
  return true;
}

bool goMm(float mm) {
  if (!homed || mm < 0 || mm > strokeMm) return false;
  m.moveTo(lround(mm * STEPS_PER_MM));
  while (m.distanceToGo()) {
    m.run();
    if ((hit(LIM_EXT) && m.distanceToGo() > 0) || (hit(LIM_RET) && m.distanceToGo() < 0 && m.currentPosition() > 100)) {
      m.setCurrentPosition(m.currentPosition()); Serial.println(F("LIMIT - stopped")); homed = false; return false;
    }
  }
  return true;
}

// cycle test: n full strokes at the set speed, then re-home slowly and report the step error (lost steps)
void cycle(int n) {
  unsigned long t0 = millis();
  for (int i = 0; i < n; i++) { if (!goMm(strokeMm - 2) || !goMm(2)) { Serial.println(F("cycle aborted")); return; } }
  float dt = (millis() - t0) / 1000.0;
  goMm(1.0);
  m.setMaxSpeed(0.5 * STEPS_PER_MM); m.move(-800);
  while (!hit(LIM_RET)) m.run();
  long err = m.currentPosition();                     // 0 if no steps were lost (switch repeatability ~ +-0.02 mm)
  m.setCurrentPosition(0); setSpeed(speedMm);
  Serial.print(F("cycles ")); Serial.print(n); Serial.print(F(" time_s ")); Serial.print(dt, 2);
  Serial.print(F(" mean_speed_mm_s ")); Serial.print(2.0 * n * (strokeMm - 4) / dt, 2);
  Serial.print(F(" home_error_steps ")); Serial.print(err); Serial.print(F(" (")); Serial.print(err / STEPS_PER_MM, 3); Serial.println(F(" mm)"));
}

// stall test against a load cell: push slowly, log force until the force stops rising (missed steps) or 300 N
void stall(float mmps) {
  setSpeed(mmps); float peak = 0; long last = m.currentPosition();
  m.moveTo(lround((strokeMm - 1) * STEPS_PER_MM));
  unsigned long tl = 0;
  while (m.distanceToGo()) {
    m.run();
    if (millis() - tl > 100) {
      tl = millis(); float f = loadN();
      if (!isnan(f)) { if (f > peak) peak = f; Serial.print(F("pos_mm ")); Serial.print(m.currentPosition() / STEPS_PER_MM, 2); Serial.print(F(" force_N ")); Serial.println(f, 1); }
      if (f > 300 || hit(LIM_EXT)) break;
    }
  }
  m.setCurrentPosition(m.currentPosition()); homed = false;
  Serial.print(F("peak_force_N ")); Serial.print(peak, 1); Serial.println(F("  (re-home before further moves)"));
}

void command(String s) {
  s.trim();
  if (s.startsWith("stroke ")) { strokeMm = s.substring(7).toFloat(); homed = false; Serial.println(F("set; home again")); }
  else if (s == "home") Serial.println(home() ? F("homed") : F("home FAILED"));
  else if (s.startsWith("go ")) Serial.println(goMm(s.substring(3).toFloat()) ? F("ok") : F("rejected"));
  else if (s.startsWith("speed ")) { setSpeed(constrain(s.substring(6).toFloat(), 0.2, 12.0)); Serial.println(F("ok")); }
  else if (s.startsWith("cycle ")) cycle(s.substring(6).toInt());
  else if (s.startsWith("stall ")) stall(s.substring(6).toFloat());
  else if (s == "tare") { long a = 0; for (int i = 0; i < 10; i++) a += hxRead(); hxOffset = a / 10; Serial.println(F("tared")); }
  else if (s.startsWith("cal ")) { long r = hxRead(); hxScale = (r - hxOffset) / s.substring(4).toFloat(); Serial.print(F("scale ")); Serial.println(hxScale); }
  else if (s == "load") { Serial.print(F("force_N ")); Serial.println(loadN(), 2); }
  else if (s == "off") { digitalWrite(EN, HIGH); Serial.println(F("disabled")); }
  else if (s == "status") {
    Serial.print(F("homed ")); Serial.print(homed); Serial.print(F(" pos_mm ")); Serial.print(m.currentPosition() / STEPS_PER_MM, 3);
    Serial.print(F(" ret ")); Serial.print(hit(LIM_RET)); Serial.print(F(" ext ")); Serial.print(hit(LIM_EXT)); Serial.print(F(" speed ")); Serial.println(speedMm);
  } else Serial.println(F("? stroke mm | home | go mm | speed mm/s | cycle n | stall mm/s | tare | cal g | load | status | off"));
}

void setup() {
  Serial.begin(115200);
  pinMode(EN, OUTPUT); digitalWrite(EN, HIGH);
  pinMode(LIM_RET, INPUT_PULLUP); pinMode(LIM_EXT, INPUT_PULLUP); pinMode(JOG_EXT, INPUT_PULLUP); pinMode(JOG_RET, INPUT_PULLUP);
  pinMode(HX_DT, INPUT); pinMode(HX_SCK, OUTPUT);
  setSpeed(speedMm);
  Serial.println(F("actuator test bench: 'stroke 80' then 'home'"));
}

void loop() {
  static String line;
  while (Serial.available()) { char c = Serial.read(); if (c == '\n') { command(line); line = ""; } else line += c; }
  // jog buttons: speed from the pot, limits always respected
  bool e = digitalRead(JOG_EXT) == LOW, r = digitalRead(JOG_RET) == LOW;
  if (e || r) {
    digitalWrite(EN, LOW);
    float v = 0.3 + analogRead(POT) / 1023.0 * 10.0;
    m.setSpeed((e ? 1 : -1) * v * STEPS_PER_MM);
    if (!(e && hit(LIM_EXT)) && !(r && hit(LIM_RET))) m.runSpeed();
  }
}
