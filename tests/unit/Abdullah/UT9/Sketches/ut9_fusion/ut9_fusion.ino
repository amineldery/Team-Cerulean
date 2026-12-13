// SYSC 4805 Team Cerulean - UT9: obstacle fusion and classifier (owner M3), revised single-unit test
// Board: Arduino Due (Programming Port). Serial Monitor 115200, line ending "Newline".
// Requirements: R6, R7. Pass (Table 9): closing flag within 600 ms of crossing 60 cm (10-sample
// window) on 10 of 10; held target labelled static after 3 +- 0.2 s on 10 of 10; smaller reading
// chosen on 10 of 10.
//
// No live sensors: the fusion and classifier functions are fed scripted distance sequences
// (with sensor-like noise) at the real sample rate, using simulated time:
//   1. static target at 30 cm       -> must never be flagged as closing
//   2. target closing at 10 cm/s from 80 cm -> closing flag within 600 ms of crossing 60 cm
//   3. target held at 50 cm         -> labelled static after 3 +- 0.2 s
//   4. ToF/ultrasonic pairs that differ by more than 10 cm -> the smaller reading is used
//
// Commands:  a  run all scenarios (10 runs each)    ?  help

// ---------------- fusion + classifier (the unit under test) ----------------
const float SAMPLE_S = 0.06f;          // fused sample every 60 ms (ultrasonic cycle)
const uint8_t WIN = 10;                // 10-sample window
const float NEAR_CM = 60.0f, CLOSING_CMS = 5.0f, STATIC_S = 3.0f, DISAGREE_CM = 10.0f;

enum FuseStatus : uint8_t { FUSE_OK, FUSE_NO_TARGET, FUSE_ERR_BOTH };
enum ObjClass : uint8_t { OBJ_NONE, OBJ_FAR, OBJ_CLOSING, OBJ_NEAR, OBJ_STATIC };
const char* className(ObjClass c) {
  switch (c) { case OBJ_NONE: return "NONE"; case OBJ_FAR: return "FAR"; case OBJ_CLOSING: return "CLOSING";
               case OBJ_NEAR: return "NEAR"; default: return "STATIC"; }
}

// Fuse one ToF and one ultrasonic reading of the same region. If both are valid and differ by more
// than 10 cm, the smaller is used (the safer choice); otherwise the ToF is used (more precise).
FuseStatus fuse(bool tofValid, float tofCm, bool usValid, float usCm, float& out) {
  if (tofValid && usValid) { out = fabs(tofCm - usCm) > DISAGREE_CM ? min(tofCm, usCm) : tofCm; return FUSE_OK; }
  if (tofValid) { out = tofCm; return FUSE_OK; }
  if (usValid)  { out = usCm;  return FUSE_OK; }
  return FUSE_NO_TARGET;
}

struct Classifier {
  float d[WIN]; uint8_t n = 0, head = 0;
  float nearStaticS = 0;
  void reset() { n = 0; head = 0; nearStaticS = 0; }
  // closing speed (cm/s, positive = approaching) from a least-squares slope over the window
  float closingSpeed() const {
    if (n < WIN) return 0;   // full 10-sample window, so noise cannot fake a closing speed
    float sx = 0, sy = 0, sxx = 0, sxy = 0;
    for (uint8_t i = 0; i < n; i++) {
      float x = i * SAMPLE_S, y = d[(head + WIN - n + i) % WIN];
      sx += x; sy += y; sxx += x * x; sxy += x * y;
    }
    float den = n * sxx - sx * sx;
    return den > 0 ? -(n * sxy - sx * sy) / den : 0;
  }
  ObjClass update(FuseStatus st, float cm) {
    if (st != FUSE_OK) { reset(); return OBJ_NONE; }
    d[head] = cm; head = (head + 1) % WIN; if (n < WIN) n++;
    if (cm >= NEAR_CM) { nearStaticS = 0; return OBJ_FAR; }
    float v = closingSpeed();
    if (v > CLOSING_CMS) { nearStaticS = 0; return OBJ_CLOSING; }
    if (fabs(v) <= CLOSING_CMS) nearStaticS += SAMPLE_S; else nearStaticS = 0;
    return nearStaticS >= STATIC_S - 1e-4f ? OBJ_STATIC : OBJ_NEAR;
  }
};

// ---------------- scripted scenarios ----------------
float noise(float a) { return a * ((random(20001) - 10000) / 10000.0f); }
// sensor-like readings of a true distance: ToF +-0.8 cm, ultrasonic +-1.5 cm
void sense(float trueCm, float& tof, float& us) { tof = trueCm + noise(0.8f); us = trueCm + noise(1.5f); }

bool scenarioStatic30() {
  int pass = 0;
  for (int run = 0; run < 10; run++) {
    Classifier c; bool flagged = false;
    for (int k = 0; k < 100; k++) { float t, u, f; sense(30, t, u); FuseStatus s = fuse(true, t, true, u, f); if (c.update(s, f) == OBJ_CLOSING) flagged = true; }
    if (!flagged) pass++;
  }
  Serial.print(F("1. static target at 30 cm: ")); Serial.print(pass); Serial.println(pass == 10 ? F(" of 10 never flagged closing  PASS") : F(" of 10  FAIL"));
  return pass == 10;
}

bool scenarioClosing() {
  int pass = 0; float worst = 0;
  for (int run = 0; run < 10; run++) {
    Classifier c; float tCross = -1, tFlag = -1;
    float phase = random(1000) / 1000.0f * SAMPLE_S;   // random sample timing vs the crossing
    for (int k = 0; k < 200 && tFlag < 0; k++) {
      float t = phase + k * SAMPLE_S, trueCm = 80 - 10 * t;
      if (tCross < 0 && trueCm < NEAR_CM) tCross = (80 - NEAR_CM) / 10.0f;   // exact crossing time
      float to, us, f; sense(trueCm, to, us); FuseStatus s = fuse(true, to, true, us, f);
      if (c.update(s, f) == OBJ_CLOSING && tCross >= 0) tFlag = t;
    }
    float lat = (tFlag - tCross) * 1000;
    worst = max(worst, lat);
    if (tFlag >= 0 && lat <= 600) pass++;
  }
  Serial.print(F("2. closing at 10 cm/s: ")); Serial.print(pass); Serial.print(F(" of 10 flagged within 600 ms, worst "));
  Serial.print(worst, 0); Serial.println(pass == 10 ? F(" ms  PASS") : F(" ms  FAIL"));
  return pass == 10;
}

bool scenarioHeld50() {
  int pass = 0; float minT = 99, maxT = 0;
  for (int run = 0; run < 10; run++) {
    Classifier c; float tStatic = -1;
    for (int k = 0; k < 200 && tStatic < 0; k++) {
      float to, us, f; sense(50, to, us); FuseStatus s = fuse(true, to, true, us, f);
      if (c.update(s, f) == OBJ_STATIC) tStatic = (k + 1) * SAMPLE_S;
    }
    minT = min(minT, tStatic); maxT = max(maxT, tStatic);
    if (tStatic >= 2.8f && tStatic <= 3.2f) pass++;
  }
  Serial.print(F("3. held at 50 cm: ")); Serial.print(pass); Serial.print(F(" of 10 static after 3 +- 0.2 s, range "));
  Serial.print(minT, 2); Serial.print(F(" to ")); Serial.print(maxT, 2); Serial.println(pass == 10 ? F(" s  PASS") : F(" s  FAIL"));
  return pass == 10;
}

bool scenarioDisagree() {
  int pass = 0;
  for (int run = 0; run < 10; run++) {
    float a = 15 + random(1000) / 10.0f, b = a + 11 + random(500) / 10.0f;   // differ by > 10 cm
    bool tofSmaller = run % 2 == 0;
    float tof = tofSmaller ? a : b, us = tofSmaller ? b : a, out;
    if (fuse(true, tof, true, us, out) == FUSE_OK && out == min(tof, us)) pass++;
  }
  Serial.print(F("4. readings differ by > 10 cm: ")); Serial.print(pass); Serial.println(pass == 10 ? F(" of 10 used the smaller  PASS") : F(" of 10  FAIL"));
  return pass == 10;
}

void runAll() {
  Serial.println(F("\n--- UT9 fusion/classifier checks (simulated time) ---"));
  bool ok = scenarioStatic30();
  ok &= scenarioClosing(); ok &= scenarioHeld50(); ok &= scenarioDisagree();
  float out;
  Serial.print(F("no valid reading -> ")); Serial.println(fuse(false, 0, false, 0, out) == FUSE_NO_TARGET ? F("FUSE_NO_TARGET (not 0 cm)  PASS") : F("FAIL"));
  Serial.println(ok ? F("UT9 overall: PASS") : F("UT9 overall: FAIL"));
}

void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis(); while (!Serial && millis() - t0 < 2000) {}
  randomSeed(analogRead(A11));
  Serial.println(F("\nUT9 fusion + classifier test (M3). a = run all, ? = help"));
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'a') runAll();
    else if (c == '?') Serial.println(F("a run all scenarios (10 runs each)"));
  }
}
