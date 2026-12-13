// SYSC 4805 Team Cerulean - UT7: dual VL53L1X ToF handler (owner M3)
// Board: Arduino Due (Programming Port). Serial Monitor 115200, line ending "Newline".
// Library: Pololu VL53L1X (Library Manager: "VL53L1X" by Pololu).
// Requirements: R6, R14. Pass (Table 9): error at most +-1 cm or 5% (Short mode, 10 target
// distances from 5 to 100 cm); at least 20 Hz per sensor; both addresses answer; error code within
// 50 ms of unplugging one sensor.
//
// Wiring (both sensors share the I2C bus with the IMU):
//   SDA -> D20, SCL -> D21, VIN -> 3.3 V, GND -> GND
//   Left  XSHUT -> D36 (re-addressed to 0x30 at start)
//   Right XSHUT -> D38 (stays at 0x29)
//   Pin choices are ours; update Table 15 in the report if you wire them differently.
//
// Commands:
//   m <cm>   measure 30 samples per sensor with a target at <cm> and log the error (do 10 distances)
//   h        rate check: readings per second per sensor over 2 s
//   a        address check: both sensors must answer (0x30 and 0x29)
//   t        toggle a live stream (5 Hz)     ?  help
// Unplug test: pull one sensor's VIN or SDA wire while it runs. The sketch prints the time from
// that sensor's last good reading to TOF_ERR. A valid "no target" (TOF_NO_TARGET) is a different
// code from a fault, as required.

#include <Wire.h>
#include <VL53L1X.h>

const uint8_t XSHUT[2] = {36, 38};
const uint8_t ADDR[2] = {0x30, 0x29};
const char* const SIDE[2] = {"left", "right"};
const uint32_t BUDGET_US = 20000;   // 20 ms timing budget
const uint32_t PERIOD_MS = 25;      // continuous ranging every 25 ms -> 40 Hz
const uint32_t POLL_MS = 3;         // how often each sensor is polled for new data
const uint32_t STALE_MS = 45;       // no new data for this long -> fault (period + margin, < 50 ms)

enum TofStatus : uint8_t { TOF_OK, TOF_NO_TARGET, TOF_NOT_READY, TOF_ERR };
const char* tofName(TofStatus s) {
  switch (s) { case TOF_OK: return "TOF_OK"; case TOF_NO_TARGET: return "TOF_NO_TARGET";
               case TOF_NOT_READY: return "TOF_NOT_READY"; default: return "TOF_ERR"; }
}

struct Tof {
  VL53L1X dev;
  TofStatus status = TOF_NOT_READY;
  float cm = 0;
  uint32_t lastDataMs = 0, lastPollMs = 0, count = 0;
};
Tof tof[2];

bool tofInitOne(uint8_t i) {
  tof[i].dev.setBus(&Wire);
  tof[i].dev.setTimeout(50);
  if (!tof[i].dev.init()) return false;
  if (ADDR[i] != 0x29) tof[i].dev.setAddress(ADDR[i]);
  tof[i].dev.setDistanceMode(VL53L1X::Short);
  tof[i].dev.setMeasurementTimingBudget(BUDGET_US);
  tof[i].dev.startContinuous(PERIOD_MS);
  tof[i].lastDataMs = millis();
  tof[i].status = TOF_NOT_READY;
  return true;
}

// Bring-up with XSHUT addressing. Returns true if both sensors started.
bool tofInit() {
  for (uint8_t i = 0; i < 2; i++) { pinMode(XSHUT[i], OUTPUT); digitalWrite(XSHUT[i], LOW); }
  uint32_t t = millis(); while (millis() - t < 10) {}             // setup only
  bool ok = true;
  for (uint8_t i = 0; i < 2; i++) {
    pinMode(XSHUT[i], INPUT);                                     // release: module pulls it up to 2.8 V
    t = millis(); while (millis() - t < 10) {}
    if (!tofInitOne(i)) { tof[i].status = TOF_ERR; ok = false; }
  }
  return ok;
}

// Call every loop. Non-blocking: polls each sensor every POLL_MS and reads only when data is ready.
TofStatus tofUpdate(uint8_t i) {
  Tof& s = tof[i];
  uint32_t now = millis();
  if (now - s.lastPollMs < POLL_MS) return s.status;
  s.lastPollMs = now;
  if (s.status == TOF_ERR) return s.status;                       // latched until reset

  bool ready = s.dev.dataReady();
  if (s.dev.last_status != 0) {                                   // I2C NACK: sensor gone
    s.status = TOF_ERR;
  } else if (ready) {
    s.dev.read(false);
    if (s.dev.last_status != 0) s.status = TOF_ERR;
    else {
      s.lastDataMs = now; s.count++;
      uint8_t rs = s.dev.ranging_data.range_status;
      if (rs == VL53L1X::RangeValid) { s.cm = s.dev.ranging_data.range_mm / 10.0f; s.status = TOF_OK; }
      else if (rs == VL53L1X::SignalFail || rs == VL53L1X::OutOfBoundsFail || rs == VL53L1X::SigmaFail) s.status = TOF_NO_TARGET;
      else if (rs == VL53L1X::HardwareFail) s.status = TOF_ERR;
      else s.status = TOF_NO_TARGET;
    }
  }
  if (s.status != TOF_ERR && now - s.lastDataMs > STALE_MS) s.status = TOF_ERR;
  return s.status;
}

// ---------------- tests ----------------
enum Mode : uint8_t { IDLE, MEASURE, RATE };
Mode mode = IDLE;
float refCm = 0, sum[2], maxErr[2];
int n[2];
uint32_t modeStartMs = 0, rate0[2], lastStreamMs = 0;
bool stream = false;
TofStatus prevStatus[2] = {TOF_NOT_READY, TOF_NOT_READY};

void finishMeasure() {
  mode = IDLE;
  for (uint8_t i = 0; i < 2; i++) {
    float tol = max(1.0f, 0.05f * refCm);
    float mean = n[i] ? sum[i] / n[i] : 0;
    Serial.print(SIDE[i]); Serial.print(F(" at ")); Serial.print(refCm, 1); Serial.print(F(" cm: mean "));
    Serial.print(mean, 2); Serial.print(F(" cm, max error ")); Serial.print(maxErr[i], 2);
    Serial.print(F(" cm over ")); Serial.print(n[i]); Serial.print(F(" samples (limit ")); Serial.print(tol, 2);
    Serial.println(n[i] >= 30 && maxErr[i] <= tol ? F(" cm)  PASS") : F(" cm)  FAIL"));
  }
}

void addressCheck() {
  for (uint8_t i = 0; i < 2; i++) {
    Wire.beginTransmission(ADDR[i]);
    bool ok = Wire.endTransmission() == 0;
    Serial.print(SIDE[i]); Serial.print(F(" at 0x")); Serial.print(ADDR[i], HEX);
    Serial.println(ok ? F(": answered  PASS") : F(": no answer  FAIL"));
  }
}

void help() { Serial.println(F("m <cm> measure | h rate | a addresses | t stream | ? help")); }

void handleLine(String cmd) {
  cmd.trim(); if (!cmd.length()) return;
  String arg = cmd.substring(1); arg.trim();
  switch (cmd[0]) {
    case 'm':
      refCm = arg.toFloat();
      if (refCm < 5 || refCm > 100) { Serial.println(F("usage: m <5-100 cm>")); break; }
      for (uint8_t i = 0; i < 2; i++) { sum[i] = 0; maxErr[i] = 0; n[i] = 0; }
      mode = MEASURE; modeStartMs = millis();
      break;
    case 'h': mode = RATE; modeStartMs = millis(); rate0[0] = tof[0].count; rate0[1] = tof[1].count; break;
    case 'a': addressCheck(); break;
    case 't': stream = !stream; break;
    case '?': help(); break;
    default: Serial.println(F("unknown command, ? for help"));
  }
}

String line;
void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis(); while (!Serial && millis() - t0 < 2000) {}
  Wire.begin(); Wire.setClock(400000);
  Serial.println(F("\nUT7 dual ToF test (M3)"));
  Serial.println(tofInit() ? F("both sensors started") : F("a sensor failed to start (TOF_ERR)"));
  help();
}

void loop() {
  uint32_t now = millis();
  for (uint8_t i = 0; i < 2; i++) {
    uint32_t before = tof[i].count;
    TofStatus s = tofUpdate(i);
    if (s == TOF_ERR && prevStatus[i] != TOF_ERR) {
      uint32_t ms = now - tof[i].lastDataMs;
      Serial.print(SIDE[i]); Serial.print(F(" TOF_ERR reported ")); Serial.print(ms);
      Serial.print(F(" ms after its last good reading  ")); Serial.println(ms <= 50 ? F("PASS (<= 50 ms)") : F("FAIL"));
    }
    prevStatus[i] = s;
    if (mode == MEASURE && tof[i].count != before && s == TOF_OK && n[i] < 30) {
      sum[i] += tof[i].cm; n[i]++; maxErr[i] = max(maxErr[i], fabs(tof[i].cm - refCm));
    }
  }
  if (mode == MEASURE && ((n[0] >= 30 && n[1] >= 30) || now - modeStartMs > 3000)) finishMeasure();
  if (mode == RATE && now - modeStartMs >= 2000) {
    mode = IDLE;
    for (uint8_t i = 0; i < 2; i++) {
      float hz = (tof[i].count - rate0[i]) / 2.0f;
      Serial.print(SIDE[i]); Serial.print(F(": ")); Serial.print(hz, 1); Serial.println(hz >= 20 ? F(" Hz  PASS (>= 20)") : F(" Hz  FAIL"));
    }
  }
  if (stream && now - lastStreamMs >= 200) {
    lastStreamMs = now;
    for (uint8_t i = 0; i < 2; i++) {
      Serial.print(SIDE[i]); Serial.print(' '); Serial.print(tof[i].cm, 1); Serial.print(F(" cm ")); Serial.print(tofName(tof[i].status)); Serial.print(F("   "));
    }
    Serial.println();
  }
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { handleLine(line); line = ""; } else line += ch;
  }
}
