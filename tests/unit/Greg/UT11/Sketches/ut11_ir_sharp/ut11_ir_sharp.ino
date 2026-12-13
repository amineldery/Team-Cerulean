// SYSC 4805 Team Cerulean - UT11: digital IR + Sharp handlers (owner M4), revised single-unit test
// Board: Arduino Due (Programming Port). Serial Monitor 115200, line ending "Newline".
// Requirements: R6, R14. Pass (Table 9): IR trip at 8 +- 2 cm and E_STOP flag set within 10 ms of
// the sensor edge on 10 of 10; Sharp error at most +-1 cm (10 distances from 3 to 15 cm).
// (Motor stop within 100 ms was moved to IT3.)
//
// Wiring:
//   VMA330 IR left  OUT -> D42, right OUT -> D44, VCC -> 3.3 V, GND -> GND (output LOW = obstacle)
//   D46 -> AD2 CH2: HIGH while the handler's E_STOP flag is set. Put AD2 CH1 on the IR OUT pin and
//          measure CH1 falling edge -> CH2 rising edge (must be <= 10 ms).
//   Sharp GP2Y0A51SK0F left Vo -> A1, right Vo -> A2, VCC -> 5 V, GND -> GND
//          (Vo stays below ~2.6 V, inside the Due's 3.3 V input range)
//   Pin choices are ours; update Table 15 in the report if you wire them differently.
//
// Commands:
//   i        IR approach log: prints the trip and release of each IR sensor with the flag latency
//   d <cm>   record the ruler distance at which the last IR trip happened (10 approaches each)
//   s <cm>   Sharp: 20 readings per sensor with a target at <cm>, log the error (10 distances, 3-15 cm)
//   c <cm>   Sharp calibration point at a known distance (do 3+ points, e.g. 3, 6, 10, 15 cm)
//   C        fit the calibration from the recorded points
//   t        toggle a live stream (5 Hz)    ?  help
//
// Non-blocking: no delay() in loop(); each handler returns a status code.

const uint8_t IR_PIN[2] = {42, 44};
const uint8_t PIN_ESTOP_MARK = 46;
const uint8_t SHARP_PIN[2] = {A1, A2};
const char* const SIDE[2] = {"left", "right"};
const uint32_t SHARP_PERIOD_MS = 10;
// Sharp model: V = A / d + B  ->  d = A / (V - B). Approximate datasheet values; calibrate with 'c'/'C'.
float sharpA[2] = {6.0f, 6.0f}, sharpB[2] = {0.1f, 0.1f};

enum SharpStatus : uint8_t { SHARP_OK, SHARP_OUT_OF_RANGE, SHARP_ERR };

// ---------------- IR handler ----------------
enum IrStatus : uint8_t { IR_CLEAR, IR_OBSTACLE };
volatile uint32_t irEdgeUs[2] = {0, 0};
volatile bool irEdge[2] = {false, false};
void irIsr0() { if (!digitalRead(IR_PIN[0])) { irEdgeUs[0] = micros(); irEdge[0] = true; } }
void irIsr1() { if (!digitalRead(IR_PIN[1])) { irEdgeUs[1] = micros(); irEdge[1] = true; } }
bool estopFlag = false;

// Call every loop. Sets the E_STOP flag as soon as either sensor reads LOW.
IrStatus irUpdate(uint8_t i) { return digitalRead(IR_PIN[i]) == LOW ? IR_OBSTACLE : IR_CLEAR; }

// ---------------- Sharp handler ----------------
float sharpV[2] = {0, 0}, sharpCm[2] = {0, 0};
SharpStatus sharpSt[2] = {SHARP_ERR, SHARP_ERR};
uint32_t sharpLastMs = 0, sharpCount = 0;
const char* sharpName(SharpStatus s) { return s == SHARP_OK ? "SHARP_OK" : s == SHARP_OUT_OF_RANGE ? "SHARP_OUT_OF_RANGE" : "SHARP_ERR"; }

SharpStatus sharpConvert(uint8_t i, float v, float& cm) {
  if (v < 0.05f || v > 3.2f) return SHARP_ERR;               // disconnected or shorted
  if (v - sharpB[i] < 0.05f) return SHARP_OUT_OF_RANGE;     // beyond ~15 cm: no target
  cm = sharpA[i] / (v - sharpB[i]);
  if (cm < 2.0f || cm > 16.0f) return SHARP_OUT_OF_RANGE;
  return SHARP_OK;
}
// Call every loop: averages 8 ADC samples per sensor every 10 ms.
void sharpUpdate() {
  if (millis() - sharpLastMs < SHARP_PERIOD_MS) return;
  sharpLastMs = millis(); sharpCount++;
  for (uint8_t i = 0; i < 2; i++) {
    uint32_t s = 0; for (int k = 0; k < 8; k++) s += analogRead(SHARP_PIN[i]);
    sharpV[i] = (s / 8.0f) * 3.3f / 4095.0f;
    sharpSt[i] = sharpConvert(i, sharpV[i], sharpCm[i]);
  }
}

// ---------------- tests ----------------
bool irLog = false, stream = false;
IrStatus irPrev[2] = {IR_CLEAR, IR_CLEAR};
int irTrips[2] = {0, 0}, irFastPass[2] = {0, 0}, irDistPass[2] = {0, 0}, irDistN[2] = {0, 0};
int lastTripSide = -1;
float irMin[2] = {99, 99}, irMax[2] = {0, 0};
// Sharp measurement
bool sharpMeas = false; float sharpRef = 0, sSum[2], sMaxErr[2]; int sN[2]; uint32_t sharpLastCount = 0;
// calibration points
const int MAXPTS = 10; float calD[2][MAXPTS], calV[2][MAXPTS]; int calN = 0;
bool calCollect = false; float calRef = 0, calSum[2]; int calK = 0;
uint32_t lastStreamMs = 0;

void fitCalibration() {
  if (calN < 2) { Serial.println(F("need at least 2 calibration points")); return; }
  for (uint8_t i = 0; i < 2; i++) {   // least squares of V against x = 1/d
    float sx = 0, sy = 0, sxx = 0, sxy = 0;
    for (int k = 0; k < calN; k++) { float x = 1.0f / calD[i][k], y = calV[i][k]; sx += x; sy += y; sxx += x * x; sxy += x * y; }
    float den = calN * sxx - sx * sx;
    if (fabs(den) < 1e-9f) continue;
    sharpA[i] = (calN * sxy - sx * sy) / den; sharpB[i] = (sy - sharpA[i] * sx) / calN;
    Serial.print(SIDE[i]); Serial.print(F(": d = ")); Serial.print(sharpA[i], 4); Serial.print(F(" / (V - ")); Serial.print(sharpB[i], 4); Serial.println(F(")"));
  }
  Serial.println(F("Copy these into sharpA/sharpB at the top of the sketch to keep them after reset."));
}

void help() { Serial.println(F("i IR log | d <cm> IR trip distance | s <cm> Sharp test | c <cm> cal point | C fit | t stream | ? help")); }

void handleLine(String cmd) {
  cmd.trim(); if (!cmd.length()) return;
  String arg = cmd.substring(1); arg.trim();
  float v = arg.toFloat();
  switch (cmd[0]) {
    case 'i': irLog = !irLog; Serial.println(irLog ? F("IR log on: approach each sensor 10 times") : F("IR log off")); break;
    case 'd':
      if (lastTripSide < 0 || v <= 0) { Serial.println(F("usage after a trip: d <cm>")); break; }
      { uint8_t i = lastTripSide; irDistN[i]++; bool ok = v >= 6 && v <= 10; if (ok) irDistPass[i]++;
        irMin[i] = min(irMin[i], v); irMax[i] = max(irMax[i], v);
        Serial.print(SIDE[i]); Serial.print(F(" trip at ")); Serial.print(v, 1); Serial.print(ok ? F(" cm  PASS") : F(" cm  FAIL"));
        Serial.print(F("   (")); Serial.print(irDistPass[i]); Serial.print(F(" of ")); Serial.print(irDistN[i]);
        Serial.print(F(" in 6-10 cm, range ")); Serial.print(irMin[i], 1); Serial.print(F(" to ")); Serial.print(irMax[i], 1); Serial.println(F(" cm)")); }
      lastTripSide = -1;
      break;
    case 's':
      if (v < 2 || v > 16) { Serial.println(F("usage: s <3-15 cm>")); break; }
      sharpRef = v; sharpMeas = true; sharpLastCount = sharpCount;
      for (uint8_t i = 0; i < 2; i++) { sSum[i] = 0; sMaxErr[i] = 0; sN[i] = 0; }
      break;
    case 'c':
      if (v < 2 || v > 16 || calN >= MAXPTS) { Serial.println(F("usage: c <cm> (up to 10 points)")); break; }
      calRef = v; calCollect = true; calK = 0; calSum[0] = calSum[1] = 0; sharpLastCount = sharpCount;
      break;
    case 'C': fitCalibration(); break;
    case 't': stream = !stream; break;
    case '?': help(); break;
    default: Serial.println(F("unknown command, ? for help"));
  }
}

String line;
void setup() {
  analogReadResolution(12);
  for (uint8_t i = 0; i < 2; i++) pinMode(IR_PIN[i], INPUT);
  attachInterrupt(digitalPinToInterrupt(IR_PIN[0]), irIsr0, FALLING);
  attachInterrupt(digitalPinToInterrupt(IR_PIN[1]), irIsr1, FALLING);
  pinMode(PIN_ESTOP_MARK, OUTPUT); digitalWrite(PIN_ESTOP_MARK, LOW);
  Serial.begin(115200);
  uint32_t t0 = millis(); while (!Serial && millis() - t0 < 2000) {}
  Serial.println(F("\nUT11 IR + Sharp test (M4)"));
  help();
}

void loop() {
  // IR: flag set in the main loop from the handler, then the marker pin, so AD2 sees the real path
  bool any = false;
  for (uint8_t i = 0; i < 2; i++) {
    IrStatus s = irUpdate(i);
    if (s == IR_OBSTACLE) any = true;
    if (s == IR_OBSTACLE && irPrev[i] == IR_CLEAR) {
      estopFlag = true; digitalWrite(PIN_ESTOP_MARK, HIGH);
      uint32_t flagUs = micros();
      noInterrupts(); uint32_t edge = irEdgeUs[i]; bool had = irEdge[i]; irEdge[i] = false; interrupts();
      float lat = had ? (flagUs - edge) / 1000.0f : 0;
      irTrips[i]++; if (lat <= 10) irFastPass[i]++;
      lastTripSide = i;
      if (irLog) {
        Serial.print(SIDE[i]); Serial.print(F(" IR trip #")); Serial.print(irTrips[i]); Serial.print(F(": E_STOP flag ")); Serial.print(lat, 3);
        Serial.print(F(" ms after the edge  ")); Serial.print(lat <= 10 ? F("PASS") : F("FAIL"));
        Serial.println(F("  -> measure the distance, then 'd <cm>'"));
      }
    }
    irPrev[i] = s;
  }
  if (!any && estopFlag) { estopFlag = false; digitalWrite(PIN_ESTOP_MARK, LOW); }

  sharpUpdate();
  if (sharpCount != sharpLastCount) {
    sharpLastCount = sharpCount;
    if (sharpMeas) {
      for (uint8_t i = 0; i < 2; i++) if (sharpSt[i] == SHARP_OK && sN[i] < 20) { sSum[i] += sharpCm[i]; sN[i]++; sMaxErr[i] = max(sMaxErr[i], fabs(sharpCm[i] - sharpRef)); }
      if (sN[0] >= 20 && sN[1] >= 20) {
        sharpMeas = false;
        for (uint8_t i = 0; i < 2; i++) {
          Serial.print(SIDE[i]); Serial.print(F(" Sharp at ")); Serial.print(sharpRef, 1); Serial.print(F(" cm: mean ")); Serial.print(sSum[i] / sN[i], 2);
          Serial.print(F(" cm, max error ")); Serial.print(sMaxErr[i], 2); Serial.println(sMaxErr[i] <= 1.0f ? F(" cm  PASS (<= 1 cm)") : F(" cm  FAIL"));
        }
      }
    }
    if (calCollect) {
      calSum[0] += sharpV[0]; calSum[1] += sharpV[1];
      if (++calK >= 50) {
        calCollect = false;
        for (uint8_t i = 0; i < 2; i++) { calD[i][calN] = calRef; calV[i][calN] = calSum[i] / calK; }
        calN++;
        Serial.print(F("cal point ")); Serial.print(calN); Serial.print(F(" at ")); Serial.print(calRef, 1); Serial.print(F(" cm: V = "));
        Serial.print(calV[0][calN - 1], 3); Serial.print(F(" / ")); Serial.println(calV[1][calN - 1], 3);
      }
    }
  }
  if (stream && millis() - lastStreamMs >= 200) {
    lastStreamMs = millis();
    for (uint8_t i = 0; i < 2; i++) {
      Serial.print(SIDE[i]); Serial.print(F(": IR ")); Serial.print(irPrev[i] == IR_OBSTACLE ? F("OBST") : F("clear"));
      Serial.print(F(", Sharp ")); Serial.print(sharpV[i], 3); Serial.print(F(" V "));
      if (sharpSt[i] == SHARP_OK) { Serial.print(sharpCm[i], 1); Serial.print(F(" cm")); } else Serial.print(sharpName(sharpSt[i]));
      Serial.print(F("   "));
    }
    Serial.println();
  }
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { handleLine(line); line = ""; } else line += ch;
  }
}
