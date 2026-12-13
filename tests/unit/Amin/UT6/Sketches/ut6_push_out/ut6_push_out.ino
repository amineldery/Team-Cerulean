// SYSC 4805 Team Cerulean - UT6: push-out routine (owner M2), revised single-unit test
// Board: Arduino Due (Programming Port). Serial Monitor 115200, line ending "Newline".
// Requirements: R3, R4. Pass (Table 9): forward 6 +- 1 cm and reverse 12 +- 1 cm on 20 of 20;
// the routine returns a done status after the reverse; abort stops the motors and returns an
// error code.
//
// Started by a serial command, with no line follower and no cubes (as in the revised Table 9).
// Put a tape mark next to a wheel before each run and measure the forward and reverse distances
// with a tape measure; enter them with 'r' to log PASS/FAIL. (The encoder distances are printed
// too, but the tape measure is the reference.)
//
// Wiring: motors PWM D6/D7, DIR D4/D5 (HIGH = forward); encoders D2 (left), D3 (right).
//
// Commands:
//   g             run the push-out routine (6 cm forward, pause, 12 cm reverse)
//   m             measurement run with a 6 s pause for reading the forward position
//   a             abort the routine part way through (any key also aborts)
//   r <fwd> <rev> record the tape-measure distances in cm for the last run, e.g. "r 6.2 11.8"
//   p <start> <forward stop> <final stop> score three ruler positions in cm
//   s             summary        ?  help

const uint8_t PWM_L = 6, DIR_L = 4, PWM_R = 7, DIR_R = 5, ENC_L = 2, ENC_R = 3;
const float WHEEL_DIAM_CM = 6.0f;   // measured ~6.0 cm on 2026-11-19 (matches Lab 3)
const float CM_PER_EDGE = 3.14159265f * WHEEL_DIAM_CM / 20;
// Encoder filter (from the Nov 19 hw_check tests): motor noise gave 2-3x extra interrupts, even at full
// duty. An edge counts only if >= 10 ms after the last counted edge AND the pin level really changed.
// At the 25 cm/s cap real edges are ~38 ms apart, so 10 ms is safe.
const uint32_t ENC_DEBOUNCE_US = 10000;
const float FWD_CM = 6.0f, REV_CM = 12.0f;
const float STOP_EARLY_CM = 0.5f;     // cut power this far before the target to allow for coasting
const int PUSH_DUTY = 120, SLOW_DUTY = 80;
const uint32_t PAUSE_MS = 250, PHASE_TIMEOUT_MS = 3000;
const uint32_t MEASURE_PAUSE_MS = 6000;

enum PushStatus : uint8_t { PO_IDLE, PO_FORWARD, PO_PAUSE, PO_REVERSE, PO_DONE, PO_ERR_ABORTED, PO_ERR_TIMEOUT };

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

// ---------------- push-out handler (the unit under test) ----------------
const char* poName(PushStatus s) {
  switch (s) { case PO_IDLE: return "PO_IDLE"; case PO_FORWARD: return "PO_FORWARD"; case PO_PAUSE: return "PO_PAUSE";
               case PO_REVERSE: return "PO_REVERSE"; case PO_DONE: return "PO_DONE";
               case PO_ERR_ABORTED: return "PO_ERR_ABORTED"; default: return "PO_ERR_TIMEOUT"; }
}
PushStatus po = PO_IDLE;
uint32_t phaseStartMs = 0, base[2];
uint32_t pauseMs = PAUSE_MS;
float fwdEnc = 0, revEnc = 0;

void drive(int duty) {   // + forward, - reverse, same on both sides
  bool fwd = duty >= 0;
  digitalWrite(DIR_L, fwd ? HIGH : LOW); digitalWrite(DIR_R, fwd ? HIGH : LOW);
  analogWrite(PWM_L, abs(duty)); analogWrite(PWM_R, abs(duty));
}
void motorsOff() { analogWrite(PWM_L, 0); analogWrite(PWM_R, 0); }
float phaseCm() { return ((encRead(0) - base[0]) + (encRead(1) - base[1])) * 0.5f * CM_PER_EDGE; }
void newPhase(PushStatus s) { po = s; phaseStartMs = millis(); base[0] = encRead(0); base[1] = encRead(1); }

PushStatus pushOutStart(uint32_t pauseDurationMs) {
  pauseMs = pauseDurationMs;
  fwdEnc = revEnc = 0;
  newPhase(PO_FORWARD);
  return po;
}
PushStatus pushOutAbort() {
  if (po == PO_FORWARD || po == PO_PAUSE || po == PO_REVERSE) { motorsOff(); po = PO_ERR_ABORTED; }
  return po;
}

// Call every loop. Returns PO_DONE once after the reverse, or an error code.
PushStatus pushOutUpdate() {
  uint32_t now = millis();
  float d = phaseCm();
  switch (po) {
    case PO_FORWARD:
      if (d >= FWD_CM - STOP_EARLY_CM) { motorsOff(); fwdEnc = d; newPhase(PO_PAUSE); break; }
      drive(d > FWD_CM - 2 ? SLOW_DUTY : PUSH_DUTY);
      if (now - phaseStartMs > PHASE_TIMEOUT_MS) { motorsOff(); po = PO_ERR_TIMEOUT; }
      break;
    case PO_PAUSE:
      if (now - phaseStartMs >= pauseMs) { fwdEnc += d; newPhase(PO_REVERSE); }   // include coast
      break;
    case PO_REVERSE:
      if (d >= REV_CM - STOP_EARLY_CM) { motorsOff(); revEnc = d; po = PO_DONE; break; }
      drive(d > REV_CM - 2 ? -SLOW_DUTY : -PUSH_DUTY);
      if (now - phaseStartMs > PHASE_TIMEOUT_MS) { motorsOff(); po = PO_ERR_TIMEOUT; }
      break;
    default: break;
  }
  return po;
}

// ---------------- test bookkeeping ----------------
int runs = 0, passes = 0;
bool awaitingTape = false;

void help() {
  Serial.println(F("g run | m run with a 6 s measuring pause | a abort | s summary | ? help"));
  Serial.println(F("p <start> <forward stop> <final stop> positions in cm | r <fwd cm> <rev cm> distances"));
}

void recordDistances(float forwardCm, float reverseCm) {
  awaitingTape = false;
  ++runs;
  const bool passed = fabs(forwardCm - FWD_CM) <= 1.0f && fabs(reverseCm - REV_CM) <= 1.0f;
  if (passed) ++passes;
  Serial.print(F("run ")); Serial.print(runs);
  Serial.print(F(": forward ")); Serial.print(forwardCm, 1);
  Serial.print(F(" cm, reverse ")); Serial.print(reverseCm, 1);
  Serial.print(passed ? F(" cm  PASS") : F(" cm  FAIL"));
  Serial.print(F("   (")); Serial.print(passes); Serial.print(F(" of ")); Serial.print(runs); Serial.println(F(")"));
}

void handleLine(String cmd) {
  cmd.trim(); if (!cmd.length()) return;
  String arg = cmd.substring(1); arg.trim();
  switch (cmd[0]) {
    case 'g':
    case 'm':
      if (po == PO_FORWARD || po == PO_PAUSE || po == PO_REVERSE) break;
      awaitingTape = false;
      pushOutStart(cmd[0] == 'm' ? MEASURE_PAUSE_MS : PAUSE_MS);
      Serial.print(F("push-out started: 6 cm forward, "));
      Serial.print(pauseMs);
      Serial.println(F(" ms pause, 12 cm reverse"));
      break;
    case 'a': Serial.print(F("abort -> ")); Serial.println(poName(pushOutAbort())); break;
    case 'r': {
      float forwardCm, reverseCm;
      if (!awaitingTape || sscanf(arg.c_str(), "%f %f", &forwardCm, &reverseCm) != 2
          || !isfinite(forwardCm) || !isfinite(reverseCm)) {
        Serial.println(F("usage after a done run: r <fwd> <rev>"));
        break;
      }
      recordDistances(forwardCm, reverseCm);
      break;
    }
    case 'p': {
      float start, forwardStop, finalStop;
      if (!awaitingTape || sscanf(arg.c_str(), "%f %f %f", &start, &forwardStop, &finalStop) != 3
          || !isfinite(start) || !isfinite(forwardStop) || !isfinite(finalStop)) {
        Serial.println(F("usage after a done run: p <start> <forward stop> <final stop>"));
        break;
      }
      Serial.print(F("Ruler positions (cm): "));
      Serial.print(start, 1); Serial.print(F(" -> "));
      Serial.print(forwardStop, 1); Serial.print(F(" -> "));
      Serial.println(finalStop, 1);
      recordDistances(forwardStop - start, forwardStop - finalStop);
      break;
    }
    case 's': Serial.print(passes); Serial.print(F(" of ")); Serial.print(runs); Serial.println(F(" runs passed (need 20 of 20)")); break;
    case '?': help(); break;
    default: Serial.println(F("unknown command, ? for help")); break;
  }
}

String line;
void setup() {
  pinMode(DIR_L, OUTPUT); pinMode(DIR_R, OUTPUT);
  motorsOff();
  pinMode(ENC_L, INPUT_PULLUP); pinMode(ENC_R, INPUT_PULLUP);
  encLevel[0] = digitalRead(ENC_L); encLevel[1] = digitalRead(ENC_R);
  attachInterrupt(digitalPinToInterrupt(ENC_L), isrL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R), isrR, CHANGE);
  Serial.begin(115200);
  uint32_t t0 = millis(); while (!Serial && millis() - t0 < 2000) {}
  Serial.println(F("\nUT6 push-out routine test (M2)"));
  help();
}

void loop() {
  bool active = po == PO_FORWARD || po == PO_PAUSE || po == PO_REVERSE;
  while (Serial.available()) {
    char ch = Serial.read();
    if (active && ch != '\n' && ch != '\r') {   // any key aborts a running routine
      Serial.print(F("abort -> ")); Serial.println(poName(pushOutAbort())); line = ""; continue;
    }
    if (ch == '\n' || ch == '\r') { handleLine(line); line = ""; } else line += ch;
  }
  PushStatus prev = po;
  pushOutUpdate();
  if (po != prev && po == PO_PAUSE && pauseMs == MEASURE_PAUSE_MS) {
    Serial.println(F("Forward stopped. Read the ruler now. Reverse starts in 6 s."));
  } else if (po != prev && (po == PO_DONE || po == PO_ERR_TIMEOUT)) {
    Serial.print(F("status ")); Serial.print(poName(po));
    if (po == PO_DONE) {
      Serial.print(F("  encoder forward ")); Serial.print(fwdEnc, 1); Serial.print(F(" cm, reverse ")); Serial.print(revEnc, 1);
      Serial.print(F(" cm. Enter p <start> <forward stop> <final stop> or r <fwd> <rev>"));
      awaitingTape = true;
    }
    Serial.println();
  }
}
