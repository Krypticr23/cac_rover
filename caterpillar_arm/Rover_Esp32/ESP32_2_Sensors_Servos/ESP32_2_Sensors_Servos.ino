/*
  Mechanism ESP32 v2 (30-pin ESP32-WROOM-32 DevKit): 4-DOF arm + 1 spare servo, 3 current sensors, 1 voltage sensor.
  USB serial 115200, line protocol. The host side is autonomy/arm/protocol.py (keep the two in step); behaviour: ARM.md.

    Host -> board                              Board -> host
    HELLO,1                                    HELLO_ACK,1,ESP32_MECHANISM,2
    PING,seq                                   PONG,seq
    JOINTS,seq,a1,a2,a3,a4,a5   (servo deg x10, 0..2700 for the 270-deg arm servos) ARM,jseq,state,a1..a5   (actual deg x10, every 50 ms)
    SPEED,seq,dps_x10   (slew limit)           CUR,ts_ms,left_mA,right_mA,total_mA,mV   (every 20 ms = 50 Hz)
    HOLD,seq    (freeze where the servos are)  OVL,reason,arm_mA     (the board's own last-line stop: it holds the servos)
    RELAX,seq   (stop driving the servos)      NACKJ,seq,CODE        (LIMITS_NOT_CONFIRMED | FORMAT | BAD_ANGLE)
    ACTION,seq,ARM_DOWN|ARM_UP|DUMP  (legacy)  ACK,ACTION,seq ... DONE,seq,NAME | NACK,seq,CODE
    ABORT,seq                                  ACK,ABORT,seq
  A JOINTS / SPEED / HOLD / RELAX seq not larger than the last one is ignored (no replay).

  Safety:
   * Servos are NOT attached until the first valid JOINTS, and never move at all while LIMITS_CONFIRMED is false (JOINTS -> NACKJ,seq,
     LIMITS_NOT_CONFIRMED, ARM state LOCKED). The first JOINTS after power-up attaches the servos at HOME_DEG (written at once, not slewed).
   * Every angle is clamped to that servo's MIN/MAX (hard clamp, the host's limits are checked again here); targets are slewed at
     SLEW_DPS (SPEED may lower it, never above MAX_SLEW_DPS), so the arm never slams.
   * Last line: arm current (total - left - right) above HARD_MA for HARD_MS -> the servos hold where they are, OVL is sent, and the
     hold is released by the next JOINTS once the current is back under HARD_MA * 0.8. The host (autonomy/arm/excavate.py) reacts long
     before this; this is for a host that is hung or lost.
   * Needs no library: servo pulses come from the ESP32 LEDC peripheral (arduino-esp32 core 2.x and 3.x).

  BEFORE FIRST USE: wire the servos to a separate 5-6 V supply (common ground!), put the arm at HOME_DEG, measure each servo's safe
  angles with the arm free and tighten the tables below, calibrate the current sensors (ZERO_MV with nothing running, MV_PER_A from
  the sensor's datasheet / a known load). LIMITS_CONFIRMED is true so the arm can be driven; set it false to lock the arm. ADC1 pins only (34, 35, 36, 39): ADC2 does not work while radio is used and shares pins with boot straps.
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
// current sensing: ADC1 pins. value mA = (pin_mV - ZERO_MV) * 1000 / MV_PER_A (sensor board dependent: e.g. ACS712-20A = 100 mV/A)
static const int PIN_I_LEFT = 34, PIN_I_RIGHT = 35, PIN_I_TOTAL = 36, PIN_V = 39;
static const float ZERO_MV[3]   = {1650.0f, 1650.0f, 1650.0f};  // sensor output with no current (left, right, total)
static const float MV_PER_A[3]  = {100.0f, 100.0f, 100.0f};
static const float V_DIVIDER    = 3.2f;                         // supply voltage = pin mV * V_DIVIDER (resistor divider on GPIO39)
static const int   ADC_SAMPLES  = 16;                           // averaged reads per channel per CUR line
static const float HARD_MA      = 4500.0f;                      // last-line arm current limit (robot.yaml arm.current.firmware_hard_mA)
static const uint32_t HARD_MS   = 200;
// true = the arm moves when the host asks (Arm_GUI / ROS mechanism_bridge). The tables above are still the defaults, NOT measured
// on this arm: move it slowly the first time, and set this back to false to lock the arm again (JOINTS -> NACKJ,LIMITS_NOT_CONFIRMED).
static const bool LIMITS_CONFIRMED = true;
// ---------------------------------------------------------------------------

static const uint32_t BAUD = 115200;
static const int LEDC_HZ = 50, LEDC_BITS = 14;

enum Mode { LOCKED, IDLE, MOVING, HOLDING, RELAXED };
Mode mode = LOCKED;
bool attached = false, ovlHold = false;
float cur[5], tgt[5];
float slew = SLEW_DPS;
long lastJ = 0, lastLegacy = -1, curSeq = 0;
String lastResult = "", action = "";
bool legacyBusy = false, legacyDump = false;
uint32_t legacyHoldUntil = 0, lastTick = 0, lastCur = 0, lastArm = 0, overSince = 0;
float mA[3] = {0, 0, 0}, supply_mV = 0, armMA = 0;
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
    if (ovlHold && armMA > HARD_MA * 0.8f) return;                       // still over the limit: stay held
    ovlHold = false;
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

static float readMv(int pin) {
  uint32_t acc = 0;
  for (int i = 0; i < ADC_SAMPLES; i++) acc += analogReadMilliVolts(pin);
  return (float)acc / ADC_SAMPLES;
}

static void sampleCurrent(uint32_t now) {
  const int pins[3] = {PIN_I_LEFT, PIN_I_RIGHT, PIN_I_TOTAL};
  for (int k = 0; k < 3; k++) {
    float a = (readMv(pins[k]) - ZERO_MV[k]) * 1000.0f / MV_PER_A[k];
    mA[k] = a;
  }
  supply_mV = readMv(PIN_V) * V_DIVIDER;
  armMA = mA[2] - mA[0] - mA[1];
  if (armMA < 0) armMA = 0;
  if (canWrite(48)) Serial.printf("CUR,%lu,%d,%d,%d,%d\n", (unsigned long)now, (int)mA[0], (int)mA[1], (int)mA[2], (int)supply_mV);
  // last line of defence: the host is supposed to react first
  if (armMA > HARD_MA) {
    if (overSince == 0) overSince = now;
    if (!ovlHold && now - overSince >= HARD_MS) {
      ovlHold = true;
      holdHere();
      if (mode == MOVING) mode = HOLDING;
      Serial.printf("OVL,ARM_HARD,%d\n", (int)armMA);
    }
  } else overSince = 0;
}

void setup() {
  Serial.begin(BAUD);
  input.reserve(120);
  for (int i = 0; i < 5; i++) cur[i] = tgt[i] = HOME_DEG[i];
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_I_LEFT, ADC_11db);
  analogSetPinAttenuation(PIN_I_RIGHT, ADC_11db);
  analogSetPinAttenuation(PIN_I_TOTAL, ADC_11db);
  analogSetPinAttenuation(PIN_V, ADC_11db);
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
  if (attached && !ovlHold) {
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
  if (now - lastCur >= 20) { lastCur = now; sampleCurrent(now); }
  if (now - lastArm >= 50) {
    lastArm = now;
    const char* st = mode == LOCKED ? "LOCKED" : mode == IDLE ? "IDLE" : mode == MOVING ? "MOVING" : mode == HOLDING ? "HOLD" : "RELAXED";
    if (canWrite(64)) Serial.printf("ARM,%ld,%s,%d,%d,%d,%d,%d\n", lastJ, st, (int)(cur[0] * 10), (int)(cur[1] * 10), (int)(cur[2] * 10), (int)(cur[3] * 10), (int)(cur[4] * 10));
  }
  delay(2);
}
