// two 3-channel line follower sensors, bench unit test, arduino due
// Scope: sensors alone. Turn motor power off before using this bench sketch.
// all six outputs are read as DIGITAL pins (D24-D29 have no adc, so no analog values here)
//
// wiring (vcc -> 3.3V on both boards, gnd -> due gnd, never feed 5V):
//   right sensor: out1 -> D24, out2 -> D25, out3 -> D26
//   left sensor:  out1 -> D27, out2 -> D28, out3 -> D29
// channel naming keeps the old convention on each board: out2 = left, out3 = center, out1 = right
//
// serial monitor at 115200:
//   t = full guided test (needs the sensors)
//   s = software-only test (decode logic, no sensors needed)
//   l = live readout, any key stops it

const uint8_t NCH = 6;
//                          L.left L.center L.right R.left R.center R.right
const uint8_t PINS[NCH] = {   28,     29,      27,     25,     26,     24 };
const char* const CH[NCH] = {"L.left", "L.center", "L.right", "R.left", "R.center", "R.right"};

// bench result: output reads 0 over close white paper, 1 over black or nothing close
// if your floor/tape reads the other way round, change this to LOW
const uint8_t DARK_LEVEL = HIGH;

const uint16_t N_SAMPLES = 200;         // samples per capture
const uint16_t TOLERANCE_PCT = 2;       // allowed wrong samples in a still capture
const uint32_t READ_LIMIT_US = 200;     // limit for one read of all 6 channels
const uint32_t SWEEP_MS = 10000;
const uint32_t PROMPT_TIMEOUT_MS = 60000;

int passCount = 0;
int totalCount = 0;

// ---------- sensor layer ----------

void readAll(bool dark[NCH]) {
  for (uint8_t i = 0; i < NCH; i++) dark[i] = (digitalRead(PINS[i]) == DARK_LEVEL);
}

// -1000 = line under left, 0 = centered, +1000 = line under right
int16_t position(bool l, bool c, bool r, bool &seen) {
  int n = (int)l + (int)c + (int)r;
  seen = n > 0;
  if (!seen) return 0;
  return (int16_t)(1000L * ((int)r - (int)l) / n);
}

// ---------- test helpers ----------

void report(const char* label, bool ok, const char* extra) {
  totalCount++;
  if (ok) passCount++;
  Serial.print(label);
  Serial.print(' ');
  Serial.print(extra);
  Serial.println(ok ? " ok" : " FAIL");
}

bool waitKey(uint32_t timeoutMs) {
  while (Serial.available()) Serial.read();
  uint32_t t = millis();
  while (!Serial.available()) {
    if (millis() - t > timeoutMs) return false;
  }
  delay(50);
  while (Serial.available()) Serial.read();
  return true;
}

// ---------- tests ----------

void ut_a() {
  Serial.println("ut_ls_a read timing");
  bool v[NCH];
  uint32_t t0 = micros();
  for (uint8_t n = 0; n < 100; n++) readAll(v);
  uint32_t per = (micros() - t0) / 100;
  char ex[24];
  snprintf(ex, sizeof(ex), "%luus", (unsigned long)per);
  report("6ch read", per < READ_LIMIT_US, ex);
}

// captures N_SAMPLES from all channels while the surface stays still
// expectDark true: every channel should read dark, false: every channel should read light
bool captureStep(const char* name, const char* prompt, bool expectDark) {
  Serial.println(prompt);
  if (!waitKey(PROMPT_TIMEOUT_MS)) {
    Serial.println("no key, step skipped");
    return false;
  }
  uint16_t darkCount[NCH] = {0};
  uint16_t flips[NCH] = {0};
  bool prev[NCH] = {false};
  for (uint16_t n = 0; n < N_SAMPLES; n++) {
    bool v[NCH];
    readAll(v);
    for (uint8_t i = 0; i < NCH; i++) {
      if (v[i]) darkCount[i]++;
      if (n > 0 && v[i] != prev[i]) flips[i]++;
      prev[i] = v[i];
    }
    delay(2);
  }
  uint16_t allowed = (uint32_t)N_SAMPLES * TOLERANCE_PCT / 100;
  bool all = true;
  for (uint8_t i = 0; i < NCH; i++) {
    char lbl[24];
    snprintf(lbl, sizeof(lbl), "%s %s", name, CH[i]);
    uint16_t wrong = expectDark ? (N_SAMPLES - darkCount[i]) : darkCount[i];
    bool ok = wrong <= allowed;
    char ex[40];
    snprintf(ex, sizeof(ex), "dark %u/%u flips %u", (unsigned)darkCount[i], (unsigned)N_SAMPLES, (unsigned)flips[i]);
    report(lbl, ok, ex);
    all = all && ok;
  }
  return all;
}

void ut_e() {
  Serial.println("ut_ls_e sweep: slide the sensors across the line and back for 10 s, send any key to start");
  if (!waitKey(PROMPT_TIMEOUT_MS)) {
    Serial.println("no key, step skipped");
    return;
  }
  Serial.println("go");
  bool state[NCH] = {false};
  bool sawDark[NCH] = {false};
  bool sawLight[NCH] = {false};
  uint8_t flips[NCH] = {0};
  bool first = true;
  uint32_t t0 = millis();
  while (millis() - t0 < SWEEP_MS) {
    bool v[NCH];
    readAll(v);
    for (uint8_t i = 0; i < NCH; i++) {
      if (!first && v[i] != state[i] && flips[i] < 255) flips[i]++;
      state[i] = v[i];
      if (v[i]) sawDark[i] = true; else sawLight[i] = true;
    }
    first = false;
    delay(5);
  }
  for (uint8_t i = 0; i < NCH; i++) {
    char lbl[24];
    snprintf(lbl, sizeof(lbl), "sweep %s", CH[i]);
    char ex[24];
    snprintf(ex, sizeof(ex), "flips %u", (unsigned)flips[i]);
    report(lbl, sawDark[i] && sawLight[i] && flips[i] >= 2, ex);
  }
}

void ut_f() {
  Serial.println("ut_ls_f decode (software only)");
  bool seen;
  int16_t p, q;
  p = position(false, false, false, seen);
  report("white lost", !seen, "");
  p = position(false, true, false, seen);
  report("center", seen && p == 0, "");
  p = position(true, false, false, seen);
  report("left only", seen && p == -1000, "");
  p = position(false, false, true, seen);
  report("right only", seen && p == 1000, "");
  p = position(true, true, false, seen);
  report("left+center", seen && p == -500, "");
  p = position(false, true, true, seen);
  report("center+right", seen && p == 500, "");
  p = position(true, true, false, seen);
  q = position(false, true, true, seen);
  report("symmetry", p == -q && p < 0, "");
  p = position(true, true, true, seen);
  report("all dark", seen && p == 0, "");
}

void summary() {
  Serial.print("pass ");
  Serial.print(passCount);
  Serial.print('/');
  Serial.println(totalCount);
}

void runAll() {
  passCount = 0;
  totalCount = 0;
  Serial.println("ut_ls start, keep about a 3 mm gap between the sensor faces and the surface");
  ut_a();

  Serial.println("ut_ls_b light surface");
  bool okL = captureStep("light", "hold both sensors over white paper, send any key", false);

  Serial.println("ut_ls_c dark surface");
  bool okD = captureStep("dark", "hold both sensors over wide black tape or black paper, send any key", true);

  if (okL && okD) {
    ut_e();
  } else {
    Serial.println("capture failed or skipped, skipping sweep");
  }
  ut_f();
  summary();
}

void live() {
  Serial.println("live: L.left L.center L.right | R.left R.center R.right (1 = dark, 0 = light), any key stops");
  while (Serial.available()) Serial.read();
  while (!Serial.available()) {
    bool v[NCH];
    readAll(v);
    for (uint8_t i = 0; i < NCH; i++) {
      Serial.print(v[i] ? 1 : 0);
      if (i == 2) Serial.print(" | ");
      else if (i < NCH - 1) Serial.print(' ');
    }
    Serial.println();
    delay(100);
  }
  delay(50);
  while (Serial.available()) Serial.read();
}

void setup() {
  Serial.begin(115200);
  for (uint8_t i = 0; i < NCH; i++) pinMode(PINS[i], INPUT);
  Serial.println("due line sensors ready, t = full test, s = software only, l = live");
}

void loop() {
  if (!Serial.available()) return;
  char c = Serial.read();
  if (c == 't') runAll();
  else if (c == 's') { passCount = 0; totalCount = 0; ut_f(); summary(); }
  else if (c == 'l') live();
}
