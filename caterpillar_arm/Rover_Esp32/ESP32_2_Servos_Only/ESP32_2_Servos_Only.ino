/*
  ESP32_2_Servos_Only: ESP32 #2 drives the four arm servos and the gate servo, and reports the supply voltage.
  Servos: base/yaw = GPIO26, shoulder = 25, elbow = 14, scoop = 13, gate (180 deg) = 27. Voltage sensor = GPIO39.

  The voltage sensor is OPTIONAL and DISPLAY ONLY: the servos work the same with or without it. It is reported only
  while GPIO39 reads a steady signal above PIN_V_MIN_MV; otherwise no CUR line is sent. This is a guess, not a real
  detection: an unconnected pin floats and can occasionally pass. A supply under about 1.6 V also counts as no sensor. The current sensors are not read and there is
  NO OVERLOAD PROTECTION. A jammed or stalled servo keeps pulling current until you cut the servo supply.

  USB serial 115200, same line protocol, so Arm_GUI works.
    HELLO,1 / PING,seq
    JOINTS,seq,a1,a2,a3,a4,a5   (deg x10; a5 = gate, 0..1800)
    SPEED,seq,dps_x10   HOLD,seq   RELAX,seq   ABORT,seq   ACTION,seq,ARM_DOWN|ARM_UP|DUMP
  The board sends ARM,jseq,state,a1..a5 every 50 ms and CUR,ts_ms,0,0,0,mV every 100 ms (sensor present)
  (the three zeros are placeholders for the currents, not measurements).

  THE FIRST JOINTS AFTER POWER-UP ATTACHES ALL FIVE SERVOS AND JUMPS THEM TO HOME_DEG: put the arm and gate there first.
*/
#include <Arduino.h>

// ----------------------------- CALIBRATE THESE -----------------------------
static const int SERVO_PIN[5]  = {26, 25, 14, 13, 27};          // yaw = GPIO26, shoulder = 25, elbow = 14, scoop = 13, spare servo = 27
// The four arm servos are 270-degree servos (angle 0..270 = pulse US_MIN..US_MAX); the spare 5th servo is assumed to be 180 degrees.
// Servo angles as measured on the arm:  yaw 45..225 (centre 135 = straight ahead), shoulder 16..180 (16 = forward, 180 = backward,
// centre 135), elbow 30..260 (260 = forward, 30 = backward, centre 200), scoop 40..250 (250 = forward, 40 = back, centre 135).
// HOME_DEG is the centre of every joint: the three links are then in one straight line.
static const int SERVO_RANGE_DEG[5] = {270, 270, 270, 270, 180}; // angle that US_MAX corresponds to, per servo
static const int MIN_DEG[5]    = {45,  16,  30,  40,   0};      // hard clamps per servo (deg); match robot.yaml arm.joints.*.limit_*
static const int MAX_DEG[5]    = {225, 180, 260, 250, 180};
static const int HOME_DEG[5]   = {135, 135, 200, 135,  90};      // where the servos start when they are first attached (the stowed pose)
static const int US_MIN[5]     = {500, 500, 500, 500, 500};     // pulse at 0 deg   (servo_min_deg in robot.yaml)
static const int US_MAX[5]     = {2500, 2500, 2500, 2500, 2500};   // pulse at SERVO_RANGE_DEG (270 deg for the arm servos)
static const float SLEW_DPS     = 40.0f;                        // default slew limit
static const float MAX_SLEW_DPS = 120.0f;                       // SPEED never exceeds this
// legacy ACTION poses (v1 hosts): ARM_DOWN, DUMP, ARM_UP = HOME_DEG
// (old poses for the previous 180-degree arm: they are clamped to MIN_DEG/MAX_DEG, not re-tuned; use JOINTS instead)
static const int DOWN_DEG[5]   = {90, 110, 110, 20, 90};
static const int DUMP_DEG[5]   = {90, 100, 100, 150, 90};
static const uint32_t DUMP_HOLD_MS = 1500;
static const int PIN_V = 39;
static const float V_DIVIDER    = 3.2f;                         // supply voltage = pin mV * V_DIVIDER; check with a multimeter
static const int ADC_SAMPLES    = 16;
static const int PIN_V_MIN_MV   = 500;                          // below this at the pin: no sensor
static const int PIN_V_NOISE_MV = 200;                          // samples further apart than this: floating pin, no sensor
// true = the arm moves when the host asks (Arm_GUI / ROS mechanism_bridge). The tables above are still the defaults, NOT measured
// on this arm: move it slowly the first time, and set this back to false to lock the arm again (JOINTS -> NACKJ,LIMITS_NOT_CONFIRMED).
static const bool LIMITS_CONFIRMED = true;
// ---------------------------------------------------------------------------

static const uint32_t BAUD = 115200;
static const int LEDC_HZ = 50, LEDC_BITS = 14;

enum Mode { LOCKED, IDLE, MOVING, HOLDING, RELAXED };
Mode mode = LOCKED;
bool attached = false;
float cur[5], tgt[5];
float slew = SLEW_DPS;
long lastJ = 0, lastLegacy = -1, curSeq = 0;
String lastResult = "", action = "";
bool legacyBusy = false, legacyDump = false;
uint32_t legacyHoldUntil = 0, lastTick = 0, lastArm = 0, lastVolt = 0;
String input = "";

static float clampDeg(int i, float d) { return d < MIN_DEG[i] ? MIN_DEG[i] : (d > MAX_DEG[i] ? MAX_DEG[i] : d); }

static void writeServo(int i, float deg) {
  float us = US_MIN[i] + (clampDeg(i, deg) / (float)SERVO_RANGE_DEG[i]) * (US_MAX[i] - US_MIN[i]);
  uint32_t duty = (uint32_t)(us / 20000.0f * ((1 << LEDC_BITS) - 1));
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(SERVO_PIN[i], duty);
#else
  ledcWrite(i, duty);
#endif
}

static void attachServos() {
  if (attached) return;
  for (int i = 0; i < 5; i++) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(SERVO_PIN[i], LEDC_HZ, LEDC_BITS);
#else
    ledcSetup(i, LEDC_HZ, LEDC_BITS);
    ledcAttachPin(SERVO_PIN[i], i);
#endif
    writeServo(i, cur[i]);
  }
  attached = true;
  if (mode == LOCKED || mode == RELAXED) mode = IDLE;
}

static void relaxServos() {
  if (!attached) return;
  for (int i = 0; i < 5; i++) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcDetach(SERVO_PIN[i]);
#else
    ledcDetachPin(SERVO_PIN[i]);
#endif
  }
  attached = false;
  mode = RELAXED;
}

static void holdHere() { for (int i = 0; i < 5; i++) tgt[i] = cur[i]; }

static bool seqOk(long seq) { if (seq <= lastJ) return false; lastJ = seq; return true; }

static void finishLegacy(const char* result) {
  if (String(result) == "DONE") Serial.printf("DONE,%ld,%s\n", curSeq, action.c_str());
  else Serial.printf("NACK,%ld,%s\n", curSeq, result);
  lastResult = result; lastLegacy = curSeq; legacyBusy = false;
}

static void startLegacy(long seq, const String& name) {
  if (seq == lastLegacy) {
    Serial.printf("ACK,ACTION,%ld\n", seq);
    if (lastResult == "DONE") Serial.printf("DONE,%ld,%s\n", seq, action.c_str()); else Serial.printf("NACK,%ld,%s\n", seq, lastResult.c_str());
    return;
  }
  if (legacyBusy) { Serial.printf("NACK,%ld,BUSY\n", seq); return; }
  if (!LIMITS_CONFIRMED) { Serial.printf("NACK,%ld,LIMITS_NOT_CONFIRMED\n", seq); lastLegacy = seq; lastResult = "LIMITS_NOT_CONFIRMED"; return; }
  if (name != "ARM_DOWN" && name != "ARM_UP" && name != "DUMP") { Serial.printf("NACK,%ld,UNKNOWN_ACTION\n", seq); return; }
  attachServos();
  curSeq = seq; action = name; legacyBusy = true; legacyDump = (name == "DUMP"); legacyHoldUntil = 0;
  Serial.printf("ACK,ACTION,%ld\n", seq);
  for (int i = 0; i < 5; i++) tgt[i] = clampDeg(i, (name == "ARM_DOWN") ? DOWN_DEG[i] : (name == "DUMP") ? DUMP_DEG[i] : HOME_DEG[i]);
  mode = MOVING;
}

static int splitInts(const String& s, int from, long* out, int maxn) {
  int n = 0, pos = from;
  while (n < maxn && pos <= (int)s.length()) {
    int c = s.indexOf(',', pos);
    String tok = (c < 0) ? s.substring(pos) : s.substring(pos, c);
    tok.trim();
    if (tok.length() == 0) return -1;
    out[n++] = tok.toInt();
    if (c < 0) break;
    pos = c + 1;
  }
  return n;
}

static void parseLine(String s) {
  s.trim();
  if (s == "HELLO,1") { Serial.println("HELLO_ACK,1,ESP32_MECHANISM,2"); return; }
  if (s.startsWith("PING,")) { Serial.println("PONG," + s.substring(5)); return; }
  if (s.startsWith("JOINTS,")) {
    long v[6];
    int n = splitInts(s, 7, v, 6);
    if (n != 6) { Serial.println("NACKJ,0,FORMAT"); return; }
    if (!seqOk(v[0])) return;
    if (!LIMITS_CONFIRMED) { Serial.printf("NACKJ,%ld,LIMITS_NOT_CONFIRMED\n", v[0]); return; }
    for (int i = 0; i < 5; i++) if (v[i + 1] < 0 || v[i + 1] > SERVO_RANGE_DEG[i] * 10) { Serial.printf("NACKJ,%ld,BAD_ANGLE\n", v[0]); return; }
    if (legacyBusy) return;
    attachServos();
    for (int i = 0; i < 5; i++) tgt[i] = clampDeg(i, v[i + 1] / 10.0f);
    mode = MOVING;
    return;
  }
  if (s.startsWith("SPEED,")) {
    long v[2];
    if (splitInts(s, 6, v, 2) != 2 || !seqOk(v[0])) return;
    float d = v[1] / 10.0f;
    slew = d < 5.0f ? 5.0f : (d > MAX_SLEW_DPS ? MAX_SLEW_DPS : d);
    return;
  }
  if (s.startsWith("HOLD,")) { long q = s.substring(5).toInt(); if (seqOk(q)) { holdHere(); if (mode == MOVING) mode = HOLDING; } return; }
  if (s.startsWith("RELAX,")) { long q = s.substring(6).toInt(); if (seqOk(q)) relaxServos(); return; }
  if (s.startsWith("ABORT,")) {
    holdHere();
    Serial.printf("ACK,ABORT,%s\n", s.substring(6).c_str());
    if (legacyBusy) finishLegacy("ABORTED");
    return;
  }
  if (s.startsWith("ACTION,")) {
    int a = s.indexOf(','), b = s.indexOf(',', a + 1);
    if (b < 0) { Serial.println("ERR,ACTION_FORMAT"); return; }
    startLegacy(s.substring(a + 1, b).toInt(), s.substring(b + 1));
    return;
  }
  Serial.println("ERR,UNKNOWN_COMMAND");
}

// Never block the servo loop on a full USB/UART TX buffer (a host that stopped reading must not freeze the arm).
static bool canWrite(size_t n) { return (size_t)Serial.availableForWrite() >= n; }

static void reportVoltage(uint32_t now) {
  uint32_t acc = 0;
  int lo = 100000, hi = 0;
  for (int i = 0; i < ADC_SAMPLES; i++) {
    int v = analogReadMilliVolts(PIN_V);
    acc += v;
    if (v < lo) lo = v;
    if (v > hi) hi = v;
  }
  if (lo < PIN_V_MIN_MV || hi - lo > PIN_V_NOISE_MV) return;    // no sensor: say nothing
  int mv = (int)((float)acc / ADC_SAMPLES * V_DIVIDER);
  if (canWrite(48)) Serial.printf("CUR,%lu,0,0,0,%d\n", (unsigned long)now, mv);
}

void setup() {
  Serial.begin(BAUD);
  input.reserve(120);
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_V, ADC_11db);
  for (int i = 0; i < 5; i++) cur[i] = tgt[i] = HOME_DEG[i];
  lastTick = micros();
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') { parseLine(input); input = ""; }
    else if (c != '\r' && input.length() < 110) input += c;
    else if (input.length() >= 110) input = "";
  }
  uint32_t nowUs = micros(), now = millis();
  float dt = (nowUs - lastTick) / 1e6f;
  lastTick = nowUs;
  if (dt > 0.1f) dt = 0.1f;
  if (attached) {
    bool allThere = true;
    for (int i = 0; i < 5; i++) {
      float step = slew * dt, d = tgt[i] - cur[i];
      if (fabsf(d) <= step) cur[i] = tgt[i]; else { cur[i] += d > 0 ? step : -step; allThere = false; }
      writeServo(i, cur[i]);
    }
    if (allThere && mode == MOVING) {
      if (legacyBusy && legacyDump && legacyHoldUntil == 0) { legacyHoldUntil = now + DUMP_HOLD_MS; }
      else if (legacyBusy && legacyDump && now >= legacyHoldUntil) { for (int i = 0; i < 5; i++) tgt[i] = HOME_DEG[i]; legacyDump = false; }
      else if (legacyBusy && !legacyDump) { finishLegacy("DONE"); mode = IDLE; }
      else if (!legacyBusy) mode = IDLE;
    }
  }
  if (now - lastVolt >= 100) { lastVolt = now; reportVoltage(now); }
  if (now - lastArm >= 50) {
    lastArm = now;
    const char* st = mode == LOCKED ? "LOCKED" : mode == IDLE ? "IDLE" : mode == MOVING ? "MOVING" : mode == HOLDING ? "HOLD" : "RELAXED";
    if (canWrite(64)) Serial.printf("ARM,%ld,%s,%d,%d,%d,%d,%d\n", lastJ, st, (int)(cur[0] * 10), (int)(cur[1] * 10), (int)(cur[2] * 10), (int)(cur[3] * 10), (int)(cur[4] * 10));
  }
  delay(2);
}
