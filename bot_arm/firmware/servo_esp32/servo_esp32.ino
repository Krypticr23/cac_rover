// Arm servo board for bot_arm (backend:=serial). ESP32, Arduino core 3.x.
//
// Serial 115200, one command per line:
//   S,<ch>,<us>    pulse width in microseconds (clamped to 400..2600) on channel ch
//   OFF,<ch>       stop the pulses on ch (servo goes limp)
//   HELLO          -> "HELLO_ACK,SERVO_ESP32,<channels>"
// Replies "ERR,<line>" to anything else. At power-up every channel is OFF.
// A channel keeps its last pulse if the host goes quiet: the arm holds its
// pose rather than dropping. Send OFF (arm_cli.py relax) to let go.
//
// Power the servos from their own 6-8.4 V supply (check the servo's rating),
// NOT from the ESP32; join the grounds.

const int PINS[] = {13, 12, 14, 27};        // channel 0..3 -> GPIO; change to your wiring
const int N = sizeof(PINS) / sizeof(PINS[0]);
const int FREQ = 50;                         // Hz
const int RES = 16;                          // bits
const uint32_t PERIOD_US = 1000000 / FREQ;

void setPulse(int ch, int us) {
  us = constrain(us, 400, 2600);
  ledcWrite(PINS[ch], (uint32_t)((uint64_t)us * ((1 << RES) - 1) / PERIOD_US));
}

void setup() {
  Serial.begin(115200);
  for (int i = 0; i < N; i++) {
    ledcAttach(PINS[i], FREQ, RES);
    ledcWrite(PINS[i], 0);                   // off
  }
}

String line;

void handle(const String &l) {
  if (l == "HELLO") {
    Serial.printf("HELLO_ACK,SERVO_ESP32,%d\n", N);
    return;
  }
  int c1 = l.indexOf(',');
  String cmd = c1 < 0 ? l : l.substring(0, c1);
  if (cmd == "S") {
    int c2 = l.indexOf(',', c1 + 1);
    int ch = l.substring(c1 + 1, c2).toInt();
    int us = l.substring(c2 + 1).toInt();
    if (c2 > 0 && ch >= 0 && ch < N && us > 0) { setPulse(ch, us); return; }
  } else if (cmd == "OFF") {
    int ch = l.substring(c1 + 1).toInt();
    if (c1 > 0 && ch >= 0 && ch < N) { ledcWrite(PINS[ch], 0); return; }
  }
  Serial.printf("ERR,%s\n", l.c_str());
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') { line.trim(); if (line.length()) handle(line); line = ""; }
    else if (line.length() < 64) line += c;
  }
}
