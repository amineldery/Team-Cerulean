// SYSC 4805 Team Cerulean - UT4: plow (owner M2)
// Board: Arduino Due (Programming Port). Serial Monitor 115200, line ending "Newline".
// Requirements: R4, R9, R13. Pass (Table 9): robot with plow at most 226 x 262 x 150 mm
// (measured with calipers); at least 9 of 10 cubes kept per push, 10 pushes of 10 cubes over 1 m.
//
// The plow is mechanical, so this sketch only gives repeatable pushes: it drives straight for
// exactly 1 m at the sweep speed (encoder-balanced), then stops. Count the cubes still in front of
// the plow after each push and enter the count with 'k'.
//
// Wiring: motors PWM D6/D7, DIR D4/D5 (HIGH = forward); encoders D2 (left), D3 (right).
//
// Commands:
//   g        push: drive 1 m forward, then stop
//   k <n>    record cubes kept on the last push (0-10)
//   m        record the calipers size check (prompts for W L H), e.g. "m 221 258 142"
//   s        summary       x  stop       ?  help

const uint8_t PWM_L = 6, DIR_L = 4, PWM_R = 7, DIR_R = 5, ENC_L = 2, ENC_R = 3;
const float WHEEL_DIAM_CM = 6.0f;   // measured ~6.0 cm on 2026-11-19 (matches Lab 3)
const float CM_PER_EDGE = 3.14159265f * WHEEL_DIAM_CM / 20;
// Encoder filter (from the Nov 19 hw_check tests): motor noise gave 2-3x extra interrupts, even at full
// duty. An edge counts only if >= 10 ms after the last counted edge AND the pin level really changed.
// At the 25 cm/s cap real edges are ~38 ms apart, so 10 ms is safe.
const uint32_t ENC_DEBOUNCE_US = 10000;
const int BASE_DUTY = 140;            // ~sweep speed; tune so the push runs near 23 cm/s
const float BALANCE_K = 6.0f;         // duty per edge of left/right count difference
const float PUSH_CM = 100.0f;

enum PushStatus : uint8_t { PUSH_IDLE, PUSH_RUNNING, PUSH_DONE, PUSH_ERR_NO_ENCODER };

volatile uint32_t encCount[2] = {0, 0}, encLastUs[2] = {0, 0};
volatile uint8_t encLevel[2] = {2, 2};
// Pin read 3 times over ~20 us, majority level used: motor-noise spikes have already gone back, so they
// are not counted (fixed the false speed peaks in UT1 on the floor, 2026-11-19).
void encEdge(uint8_t s) {
  uint32_t t = micros();
  if (t - encLastUs[s] < ENC_DEBOUNCE_US) return;                      // too soon after the last edge
  uint8_t pin = s ? ENC_R : ENC_L, highs = 0;
  for (uint8_t k = 0; k < 3; k++) { delayMicroseconds(7); highs += digitalRead(pin); }
  uint8_t lv = highs >= 2 ? HIGH : LOW;
  if (lv == encLevel[s]) return;                                       // level did not really change
  encLastUs[s] = t; encLevel[s] = lv; encCount[s]++;
}
void isrL() { encEdge(0); }
void isrR() { encEdge(1); }
uint32_t encRead(uint8_t s) { noInterrupts(); uint32_t n = encCount[s]; interrupts(); return n; }

PushStatus status = PUSH_IDLE;
uint32_t c0[2], startMs = 0, lastMoveMs = 0, lastSum = 0;

void setDuty(uint8_t side, int duty) {
  duty = constrain(duty, 0, 255);
  digitalWrite(side ? DIR_R : DIR_L, HIGH);
  analogWrite(side ? PWM_R : PWM_L, duty);
}
void stopMotors() { analogWrite(PWM_L, 0); analogWrite(PWM_R, 0); }

PushStatus pushStart() {
  c0[0] = encRead(0); c0[1] = encRead(1);
  startMs = lastMoveMs = millis(); lastSum = 0;
  status = PUSH_RUNNING;
  return status;
}

// Call every loop while running. Returns the status.
PushStatus pushUpdate() {
  if (status != PUSH_RUNNING) return status;
  int32_t dl = encRead(0) - c0[0], dr = encRead(1) - c0[1];
  float dist = (dl + dr) * 0.5f * CM_PER_EDGE;
  if ((uint32_t)(dl + dr) != lastSum) { lastSum = dl + dr; lastMoveMs = millis(); }
  if (millis() - lastMoveMs > 1000) { stopMotors(); status = PUSH_ERR_NO_ENCODER; return status; }
  if (dist >= PUSH_CM) {
    stopMotors(); status = PUSH_DONE;
    Serial.print(F("push done: ")); Serial.print(dist, 1); Serial.print(F(" cm in "));
    Serial.print((millis() - startMs) / 1000.0f, 2); Serial.print(F(" s (L ")); Serial.print(dl);
    Serial.print(F(", R ")); Serial.print(dr); Serial.println(F(" edges). Count the cubes, then 'k <n>'."));
    return status;
  }
  float trim = BALANCE_K * (dl - dr);   // left ahead -> slow left, speed right
  setDuty(0, BASE_DUTY - trim); setDuty(1, BASE_DUTY + trim);
  return status;
}

int pushes = 0, minKept = 99, passCount = 0;
void help() { Serial.println(F("g push 1 m | k <n> cubes kept | m <W> <L> <H> size in mm | s summary | x stop | ? help")); }

void handleLine(String cmd) {
  cmd.trim(); if (!cmd.length()) return;
  char c = cmd[0];
  String arg = cmd.substring(1); arg.trim();
  switch (c) {
    case 'g': if (status != PUSH_RUNNING) { pushStart(); Serial.println(F("pushing 1 m...")); } break;
    case 'x': stopMotors(); status = PUSH_IDLE; Serial.println(F("stopped")); break;
    case 'k': {
      int n = arg.toInt();
      if (n < 0 || n > 10 || !arg.length()) { Serial.println(F("usage: k <0-10>")); break; }
      pushes++; minKept = min(minKept, n); if (n >= 9) passCount++;
      Serial.print(F("push ")); Serial.print(pushes); Serial.print(F(": ")); Serial.print(n);
      Serial.println(n >= 9 ? F(" of 10 kept  PASS") : F(" of 10 kept  FAIL"));
      break;
    }
    case 'm': {
      float w = 0, l = 0, h = 0;
      if (sscanf(arg.c_str(), "%f %f %f", &w, &l, &h) != 3) { Serial.println(F("usage: m <W> <L> <H> (mm)")); break; }
      bool ok = w <= 226 && l <= 262 && h <= 150;
      Serial.print(F("size ")); Serial.print(w, 0); Serial.print(F(" x ")); Serial.print(l, 0); Serial.print(F(" x "));
      Serial.print(h, 0); Serial.println(ok ? F(" mm  PASS (<= 226 x 262 x 150)") : F(" mm  FAIL"));
      break;
    }
    case 's':
      Serial.print(F("pushes ")); Serial.print(pushes); Serial.print(F(", passed ")); Serial.print(passCount);
      Serial.print(F(", worst ")); Serial.print(pushes ? minKept : 0); Serial.println(F(" of 10 kept"));
      break;
    case '?': help(); break;
    default: Serial.println(F("unknown command, ? for help"));
  }
}

String line;
void setup() {
  pinMode(DIR_L, OUTPUT); pinMode(DIR_R, OUTPUT);
  stopMotors();
  pinMode(ENC_L, INPUT_PULLUP); pinMode(ENC_R, INPUT_PULLUP);
  encLevel[0] = digitalRead(ENC_L); encLevel[1] = digitalRead(ENC_R);
  attachInterrupt(digitalPinToInterrupt(ENC_L), isrL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R), isrR, CHANGE);
  Serial.begin(115200);
  uint32_t t0 = millis(); while (!Serial && millis() - t0 < 2000) {}
  Serial.println(F("\nUT4 plow push test (M2)"));
  help();
}

void loop() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (status == PUSH_RUNNING && ch != '\n' && ch != '\r') { stopMotors(); status = PUSH_IDLE; Serial.println(F("stopped")); line = ""; continue; }
    if (ch == '\n' || ch == '\r') { handleLine(line); line = ""; } else line += ch;
  }
  PushStatus prev = status;
  pushUpdate();
  if (status == PUSH_ERR_NO_ENCODER && prev != status) Serial.println(F("PUSH_ERR_NO_ENCODER: no encoder edges for 1 s, motors stopped"));
}
