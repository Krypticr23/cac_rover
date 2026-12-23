/*
  ESP32 motor controller v2 (perfboard v2) for Caterpillar autonomy.  The v1 sketch (../motor_esp32) is untouched.

  Hardware: 38-pin ESP32 DevKit, 2x Cytron MDD10A (PWM + DIR), 4 quadrature encoders, FlySky iBUS receiver.
    Order everywhere: FL, FR, RL, RR.
    Driver 1 (left):  M1 = FL (PWM GPIO5,  DIR GPIO17)   M2 = RL (PWM GPIO18, DIR GPIO12)
    Driver 2 (right): M1 = FR (PWM GPIO4,  DIR GPIO16)   M2 = RR (PWM GPIO21, DIR GPIO22)
    Encoders A/B:  FL 13/14   FR 27/26   RL 25/23   RR 33/32      (3.3 V logic ONLY: a 5 V encoder needs a level shifter / divider)
    iBUS receiver: GPIO19 (UART2 RX), 115200 8N1
  STRAPPING PINS: GPIO12 (RL DIR) must be LOW at boot (HIGH selects 1.8 V flash and the board will not boot); GPIO5 (FL PWM) is
  sampled at boot too. The MDD10A DIR input must therefore not pull GPIO12 high while the ESP32 resets (see HARDWARE_V2.md).

  Host protocol (115200, newline terminated) - the v1 commands are byte-identical:
    HELLO,1            -> HELLO_ACK,1,ESP32_ROVER,1
    DRIVE,seq,l,r      -> ACK,DRIVE,seq,l,r   (l, r in -255..255; ERR,DRIVE_RANGE / DRIVE_PARSE / DRIVE_FORMAT)
    STOP,seq           -> ACK,STOP,seq
    PING,seq           -> PONG,seq
    (every 50 ms)         RC,ch5,left,right
  NEW in v2 (owner request, PLAN_v8 D3):
    ENC,ts_ms,fl,fr,rl,rr   cumulative SIGNED quadrature counts since boot (x4 decoding, forward = positive after ENC_INV), sent at
                            ENC_HZ_DEFAULT (50 Hz) and on request. ts_ms = millis() when the four counters were read.
    ENC?                    -> one ENC line now
    ENCRATE,hz              -> ACK,ENCRATE,hz   (0 = off, max 200); ERR,ENCRATE_RANGE
    CAPS?                   -> CAPS,hw=v2,enc=1,enc_hz=<n>,pcnt=4

  Safety policy (unchanged from v1): valid CH5 > 1500 = manual; valid receiver at/below threshold = host autonomy; no valid receiver =
  host autonomy; host command timeout (300 ms) always stops.

  Encoders use the ESP32 PCNT hardware (new driver, IDF 5 / arduino-esp32 >= 3.0): 2 channels per unit give x4 counting, the 16-bit
  counter is extended to 32 bits by the driver (accum_count) and a glitch filter drops pulses shorter than ENC_GLITCH_NS.
  Run on the rover 2026-12-23, wheels off the ground: forward, backward, left, right, host e-stop.
*/
#include <Arduino.h>
#if __has_include(<esp_arduino_version.h>)
#include <esp_arduino_version.h>
#endif
#if !defined(ESP_ARDUINO_VERSION_MAJOR) || ESP_ARDUINO_VERSION_MAJOR < 3
#error "motor_esp32_v2 needs arduino-esp32 3.x (the new PCNT driver, ledcAttach)"
#endif
#include "driver/pulse_cnt.h"

// ---------------------------------------------------------------- pins (order FL, FR, RL, RR)
static const int RX_IBUS = 19;
static const int PWM_PIN[4] = { 5, 4, 18, 21 };
static const int DIR_PIN[4] = { 17, 16, 12, 22 };
static const int ENC_A[4] = { 13, 27, 25, 33 };
static const int ENC_B[4] = { 14, 26, 23, 32 };
static const bool ENC_PULLUP = true;          // internal pull-up (open-collector encoders); harmless for push-pull ones

// ---------------------------------------------------------------- per-wheel direction fixes (no re-wiring needed)
// 2026-12-23: directions fixed HERE, so RC and the Jetson agree: positive = rover forward, counts UP going forward.
// Matches the wiring after the RL/RR rework. With this sketch the Jetson bridge must run with
// swap_sides:=false invert_left:=false invert_right:=false (otherwise it reverses everything again).
//                               FL     FR     RL     RR
static const bool INV[4]     = { true,  true,  true,  false };  // motor: reverse the DIR meaning of this wheel
static const bool ENC_INV[4] = { true,  true,  false, true  };  // encoder: reverse the counting sign of this wheel (forward must be +)

static const int CH_STEER = 0, CH_THROTTLE = 1, CH5 = 4, OVERRIDE = 1500;
static const uint32_t BAUD = 115200, IBUS_TIMEOUT = 300, HOST_TIMEOUT = 300, RC_PERIOD_MS = 50;
static const int PWM_MAX = 255;
static const uint32_t PWM_HZ = 20000;          // above hearing, inside the MDD10A limit (20 kHz)
static const uint8_t PWM_BITS = 8;

// ---------------------------------------------------------------- encoder settings
static const int ENC_LIMIT = 30000;            // PCNT 16-bit hardware limit used for the 32-bit extension (must be < 32767)
static const uint32_t ENC_GLITCH_NS = 1000;    // pulses shorter than this are noise (max 12750 ns at 80 MHz APB)
static const int ENC_HZ_DEFAULT = 50, ENC_HZ_MAX = 200;

uint8_t frame[32];
int fi = 0;
uint16_t ch[14] = { 0 };
bool rcValid = false;
uint32_t lastRC = 0, lastHost = 0, lastTelem = 0, lastEnc = 0;
int hostL = 0, hostR = 0, rcL = 0, rcR = 0, rc5 = 0;
int encHz = ENC_HZ_DEFAULT;
bool hostSeen = false;
bool encOk = false;
pcnt_unit_handle_t pcntUnit[4] = { NULL, NULL, NULL, NULL };
String input;

// ---------------------------------------------------------------- PWM
void pwmBegin() {
  for (int i = 0; i < 4; i++) {
    ledcAttach(PWM_PIN[i], PWM_HZ, PWM_BITS);
    ledcWrite(PWM_PIN[i], 0);
  }
}
void pwmWriteMotor(int i, int v) {
  ledcWrite(PWM_PIN[i], v);
}
void oneMotor(int i, int v) {
  v = constrain(v, -PWM_MAX, PWM_MAX);
  if (INV[i]) v = -v;
  digitalWrite(DIR_PIN[i], v > 0 ? HIGH : LOW);
  pwmWriteMotor(i, abs(v));
}
void stopAll() {
  for (int i = 0; i < 4; i++) {
    pwmWriteMotor(i, 0);
    digitalWrite(DIR_PIN[i], LOW);
  }
}
void drive(int l, int r) {
  l = constrain(l, -PWM_MAX, PWM_MAX);
  r = constrain(r, -PWM_MAX, PWM_MAX);
  oneMotor(0, l);   // FL
  oneMotor(2, l);   // RL
  oneMotor(1, r);   // FR
  oneMotor(3, r);   // RR
}

// ---------------------------------------------------------------- encoders (PCNT, x4 quadrature)
bool encBegin() {
  bool ok = true;
  for (int i = 0; i < 4; i++) {
    pinMode(ENC_A[i], ENC_PULLUP ? INPUT_PULLUP : INPUT);
    pinMode(ENC_B[i], ENC_PULLUP ? INPUT_PULLUP : INPUT);
    pcnt_unit_config_t uc;
    memset(&uc, 0, sizeof(uc));
    uc.low_limit = -ENC_LIMIT;
    uc.high_limit = ENC_LIMIT;
    uc.flags.accum_count = 1;                 // the driver adds +-ENC_LIMIT on overflow: get_count returns the 32-bit total
    ok = ok && pcnt_new_unit(&uc, &pcntUnit[i]) == ESP_OK;
    if (!pcntUnit[i]) continue;
    pcnt_glitch_filter_config_t fc;
    fc.max_glitch_ns = ENC_GLITCH_NS;
    ok = ok && pcnt_unit_set_glitch_filter(pcntUnit[i], &fc) == ESP_OK;
    pcnt_chan_config_t ca, cb;
    memset(&ca, 0, sizeof(ca));
    memset(&cb, 0, sizeof(cb));
    ca.edge_gpio_num = ENC_A[i];
    ca.level_gpio_num = ENC_B[i];
    cb.edge_gpio_num = ENC_B[i];
    cb.level_gpio_num = ENC_A[i];
    pcnt_channel_handle_t chA = NULL, chB = NULL;
    ok = ok && pcnt_new_channel(pcntUnit[i], &ca, &chA) == ESP_OK;
    ok = ok && pcnt_new_channel(pcntUnit[i], &cb, &chB) == ESP_OK;
    if (!chA || !chB) continue;
    // Standard quadrature decode: each channel counts BOTH edges of its signal, direction from the other signal => x4.
    pcnt_channel_set_edge_action(chA, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE);
    pcnt_channel_set_level_action(chA, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
    pcnt_channel_set_edge_action(chB, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE);
    pcnt_channel_set_level_action(chB, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
    ok = ok && pcnt_unit_add_watch_point(pcntUnit[i], ENC_LIMIT) == ESP_OK;     // required by accum_count
    ok = ok && pcnt_unit_add_watch_point(pcntUnit[i], -ENC_LIMIT) == ESP_OK;
    ok = ok && pcnt_unit_enable(pcntUnit[i]) == ESP_OK;
    ok = ok && pcnt_unit_clear_count(pcntUnit[i]) == ESP_OK;
    ok = ok && pcnt_unit_start(pcntUnit[i]) == ESP_OK;
  }
  return ok;
}
void encRead(int32_t out[4]) {
  for (int i = 0; i < 4; i++) {
    int c = 0;
    if (encOk && pcntUnit[i]) pcnt_unit_get_count(pcntUnit[i], &c);
    out[i] = ENC_INV[i] ? -(int32_t)c : (int32_t)c;
  }
}
// Never block the control loop on a full USB/UART TX buffer (a host that stopped reading must not freeze the deadman).
bool canWrite(size_t n) {
  return (size_t)Serial.availableForWrite() >= n;
}
void sendEnc() {
  if (!encOk || !canWrite(64)) return;
  int32_t c[4];
  uint32_t ts = millis();
  encRead(c);
  Serial.printf("ENC,%lu,%ld,%ld,%ld,%ld\n", (unsigned long)ts, (long)c[0], (long)c[1], (long)c[2], (long)c[3]);
}

// ---------------------------------------------------------------- iBUS / RC
int channelCmd(uint16_t v) {
  int x = constrain((int)v, 1000, 2000) - 1500;
  if (abs(x) <= 25) return 0;
  x += x > 0 ? -25 : 25;
  return constrain(map(x, -475, 475, -255, 255), -255, 255);
}
bool validFrame() {
  if (frame[0] != 0x20 || frame[1] != 0x40) return false;
  uint16_t sum = 0xFFFF;
  for (int i = 0; i < 30; i++) sum -= frame[i];
  return sum == ((uint16_t)frame[30] | ((uint16_t)frame[31] << 8));
}
void acceptFrame() {
  for (int i = 0; i < 14; i++) ch[i] = (uint16_t)frame[2 + 2 * i] | ((uint16_t)frame[3 + 2 * i] << 8);
  for (int i = 0; i < 5; i++)
    if (ch[i] < 750 || ch[i] > 2250) return;
  rcValid = true;
  lastRC = millis();
  rc5 = ch[CH5];
  int s = channelCmd(ch[CH_STEER]), t = channelCmd(ch[CH_THROTTLE]);
  rcL = constrain(t + s, -255, 255);
  rcR = constrain(t - s, -255, 255);
  int mx = max(abs(rcL), abs(rcR));
  if (mx > 255) {
    rcL = rcL * 255 / mx;
    rcR = rcR * 255 / mx;
  }
}
void readIBUS() {
  while (Serial2.available()) {
    uint8_t b = Serial2.read();
    if (fi == 0) {
      if (b == 0x20) frame[fi++] = b;
      continue;
    }
    if (fi == 1) {
      if (b == 0x40) frame[fi++] = b;
      else fi = (b == 0x20) ? 1 : 0;
      continue;
    }
    frame[fi++] = b;
    if (fi == 32) {
      if (validFrame()) acceptFrame();
      fi = 0;
    }
  }
  if (rcValid && millis() - lastRC > IBUS_TIMEOUT) {
    rcValid = false;
    rc5 = 0;
    rcL = rcR = 0;
  }
}

// ---------------------------------------------------------------- host protocol
void parseLine(String s) {
  s.trim();

  if (s == "HELLO,1") {
    Serial.println("HELLO_ACK,1,ESP32_ROVER,1");
    return;
  }

  if (s.startsWith("PING,")) {
    Serial.println("PONG," + s.substring(5));
    return;
  }

  if (s == "ENC?") {
    sendEnc();
    return;
  }

  if (s == "CAPS?") {
    Serial.printf("CAPS,hw=v2,enc=%d,enc_hz=%d,pcnt=4\n", encOk ? 1 : 0, encHz);
    return;
  }

  if (s.startsWith("ENCRATE,")) {
    long hz;
    if (sscanf(s.c_str() + 8, "%ld", &hz) != 1) {
      Serial.println("ERR,ENCRATE_PARSE");
    } else if (hz < 0 || hz > ENC_HZ_MAX) {
      Serial.println("ERR,ENCRATE_RANGE");
    } else {
      encHz = (int)hz;
      Serial.printf("ACK,ENCRATE,%ld\n", hz);
    }
    return;
  }

  if (s.startsWith("DRIVE,")) {
    long q, l, r;

    int a = s.indexOf(',');
    int b = s.indexOf(',', a + 1);
    int c = s.indexOf(',', b + 1);

    if (a < 0 || b < 0 || c < 0) {
      Serial.println("ERR,DRIVE_FORMAT");
      return;
    }

    if (sscanf(s.c_str() + a + 1, "%ld,%ld,%ld", &q, &l, &r) == 3) {
      if (l < -255 || l > 255 || r < -255 || r > 255) {
        Serial.println("ERR,DRIVE_RANGE");
        return;
      }

      hostL = l;
      hostR = r;
      hostSeen = true;
      lastHost = millis();

      Serial.printf("ACK,DRIVE,%ld,%ld,%ld\n", q, l, r);
    } else {
      Serial.println("ERR,DRIVE_PARSE");
    }

    return;
  }

  if (s.startsWith("STOP,")) {
    String seq = s.substring(5);

    hostL = 0;
    hostR = 0;
    hostSeen = true;
    lastHost = millis();

    stopAll();

    Serial.println("ACK,STOP," + seq);
    return;
  }

  Serial.println("ERR,UNKNOWN_COMMAND");
}
void readUSB() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      parseLine(input);
      input = "";
    } else if (c != '\r' && input.length() < 120) input += c;
    else if (input.length() >= 120) input = "";
  }
}

void setup() {
  // Direction pins first and LOW: GPIO12 is a strapping pin.
  for (int i = 0; i < 4; i++) {
    pinMode(DIR_PIN[i], OUTPUT);
    digitalWrite(DIR_PIN[i], LOW);
  }
  pwmBegin();
  stopAll();
  Serial.begin(BAUD);
  Serial2.begin(BAUD, SERIAL_8N1, RX_IBUS, -1);
  input.reserve(128);
  encOk = encBegin();
  if (!encOk) Serial.println("ERR,ENC_INIT");   // the drive side keeps working without encoders
}

void loop() {
  readIBUS();
  readUSB();
  bool manual = rcValid && rc5 > OVERRIDE;
  if (manual) drive(rcL, rcR);
  else if (!hostSeen || millis() - lastHost > HOST_TIMEOUT) stopAll();
  else drive(hostL, hostR);
  uint32_t now = millis();
  if (now - lastTelem >= RC_PERIOD_MS) {
    lastTelem = now;
    if (canWrite(40)) Serial.printf("RC,%d,%d,%d\n", rcValid ? rc5 : 0, rcValid ? rcL : 0, rcValid ? rcR : 0);
  }
  if (encHz > 0 && now - lastEnc >= (uint32_t)(1000 / encHz)) {
    lastEnc = now;
    sendEnc();
  }
}
