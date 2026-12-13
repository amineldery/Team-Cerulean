// SYSC 4805 Team Cerulean - UT3: heading and turn controller (owner M1), revised single-unit test
// Board: Arduino Due (Programming Port). Serial Monitor 115200, line ending "Newline".
// Requirements: R5, R11. Pass (Table 9): correction always toward the lane heading and wheel
// commands never above the 25 cm/s cap; simulated turns end within +-3 deg and simulated shifts
// within 20 +- 2 cm, on 10 of 10.
//
// No sensors or motors: the controller runs on the Due against a simulated robot (heading and
// distance inputs replace the IMU and encoders). The same controller functions are used on the
// robot later, with real IMU and encoder values, in IT1.
//
// Commands:
//   a   run all checks (sweep, 10 x 90 deg, 10 x 180 deg, 10 x 20 cm shift)
//   s   heading-error sweep -20..+20 deg only       t   turns only      l   lane shifts only
//   ?   help

// ---------------- controller (the unit under test) ----------------
const float SPEED_CAP_CMS = 25.0f;
const float HOLD_KP = 0.8f;            // cm/s of differential per degree of heading error
const float TURN_KP = 0.35f, TURN_MAX_CMS = 12.0f, TURN_MIN_CMS = 3.0f;
const float TURN_DONE_DEG = 1.0f;      // turn finishes when |error| < 1 deg and the rate is low
const float SHIFT_CMS = 15.0f;

struct Sim { float x, y, hdg, vl, vr, rate; };

enum CtlStatus : uint8_t { CTL_RUNNING, CTL_DONE, CTL_ERR_ARG };

float wrap180(float a) { while (a > 180) a -= 360; while (a < -180) a += 360; return a; }
float capCms(float v) { return constrain(v, -SPEED_CAP_CMS, SPEED_CAP_CMS); }

// Heading hold while driving a lane. error = heading - lane heading (deg, CCW positive).
// Positive error (turned left of the lane) -> right wheel slower, so the robot turns back right.
CtlStatus headingHold(float headingDeg, float laneDeg, float baseCms, float& left, float& right) {
  if (baseCms < 0 || baseCms > SPEED_CAP_CMS) return CTL_ERR_ARG;
  float err = wrap180(headingDeg - laneDeg);
  float corr = HOLD_KP * err;
  left = capCms(baseCms + corr);
  right = capCms(baseCms - corr);
  // keep the faster wheel at or below the cap without losing the correction direction
  float over = max(left, right) - SPEED_CAP_CMS;
  if (over > 0) { left -= over; right -= over; }
  return CTL_RUNNING;
}

// In-place turn toward targetDeg. Returns CTL_DONE when the heading is within TURN_DONE_DEG.
CtlStatus turnStep(float headingDeg, float targetDeg, float rateDps, float& left, float& right) {
  float err = wrap180(targetDeg - headingDeg);   // positive = need to turn CCW (left)
  if (fabs(err) < TURN_DONE_DEG && fabs(rateDps) < 5.0f) { left = right = 0; return CTL_DONE; }
  float mag = constrain(TURN_KP * fabs(err), TURN_MIN_CMS, TURN_MAX_CMS);
  left = err > 0 ? -mag : mag;
  right = -left;
  return CTL_RUNNING;
}

// Straight move of distCm, slowing near the end. Returns CTL_DONE when the distance is reached.
CtlStatus moveStep(float travelledCm, float distCm, float& left, float& right) {
  float rem = distCm - travelledCm;
  if (rem <= 0.2f) { left = right = 0; return CTL_DONE; }
  float v = constrain(rem * 2.0f, 3.0f, SHIFT_CMS);
  left = right = v;
  return CTL_RUNNING;
}

// ---------------- simulated robot ----------------
const float TRACK_CM = 15.0f;      // TODO: measure wheel track on the robot
const float DT = 0.01f;            // 100 Hz, like the real control loop
float noise(float a) { return a * ((random(20001) - 10000) / 10000.0f); }

void simStep(Sim& s, float cmdL, float cmdR) {
  const float tau = 0.08f;                        // motor lag
  s.vl += (cmdL * (1 + noise(0.04f)) - s.vl) * DT / tau;
  s.vr += (cmdR * (1 + noise(0.04f)) - s.vr) * DT / tau;
  float v = 0.5f * (s.vl + s.vr);
  s.rate = (s.vr - s.vl) / TRACK_CM * 57.2958f;   // deg/s
  s.hdg += s.rate * DT;
  s.x += v * cos(s.hdg / 57.2958f) * DT;
  s.y += v * sin(s.hdg / 57.2958f) * DT;
}
void coast(Sim& s) { for (int i = 0; i < 40; i++) simStep(s, 0, 0); }   // stop and settle

// ---------------- checks ----------------
bool sweepCheck() {
  int bad = 0, n = 0;
  float worstCmd = 0;
  for (int e = -20; e <= 20; e++) {
    float l, r;
    headingHold(e, 0, 23.5f, l, r);
    n++;
    worstCmd = max(worstCmd, max(l, r));
    bool towardLane = (e > 0 && l > r) || (e < 0 && r > l) || (e == 0 && fabs(l - r) < 1e-3f);
    const bool ok = towardLane && l <= SPEED_CAP_CMS && r <= SPEED_CAP_CMS;
    if (!ok) bad++;
    Serial.print(F("error_deg=")); Serial.print(e);
    Serial.print(F("  left_cm_s=")); Serial.print(l, 2);
    Serial.print(F("  right_cm_s=")); Serial.print(r, 2);
    Serial.println(ok ? F("  PASS") : F("  FAIL"));
  }
  Serial.print(F("Sweep -20..+20 deg: ")); Serial.print(n - bad); Serial.print(F(" of ")); Serial.print(n);
  Serial.print(F(" correct, highest wheel command ")); Serial.print(worstCmd, 2);
  Serial.println(bad == 0 && worstCmd <= SPEED_CAP_CMS ? F(" cm/s  PASS") : F(" cm/s  FAIL"));
  return bad == 0;
}

bool turnCheck(float angle) {
  int pass = 0; float worst = 0;
  for (int run = 0; run < 10; run++) {
    Sim s = {0, 0, noise(2.0f), 0, 0, 0};
    float start = s.hdg, target = start + angle, l, r;
    int steps = 0;
    while (turnStep(s.hdg, target, s.rate, l, r) == CTL_RUNNING && steps < 3000) { simStep(s, l, r); steps++; }
    coast(s);
    float err = wrap180(s.hdg - target);
    worst = max(worst, fabs(err));
    if (fabs(err) <= 3.0f && steps < 3000) pass++;
  }
  Serial.print(F("Turn ")); Serial.print(angle, 0); Serial.print(F(" deg: ")); Serial.print(pass);
  Serial.print(F(" of 10 within +-3 deg, worst error ")); Serial.print(worst, 2);
  Serial.println(pass == 10 ? F(" deg  PASS") : F(" deg  FAIL"));
  return pass == 10;
}

bool shiftCheck() {
  int pass = 0; float worst = 0, minS = 999, maxS = 0;
  for (int run = 0; run < 10; run++) {
    Sim s = {0, 0, 0, 0, 0, 0};
    float l, r; int steps = 0;
    // U-turn shift as on the robot: turn 90 left, move 20 cm, turn 90 left
    while (turnStep(s.hdg, 90, s.rate, l, r) == CTL_RUNNING && steps++ < 3000) simStep(s, l, r);
    coast(s);
    float x0 = s.x, y0 = s.y;
    while (moveStep(sqrt(sq(s.x - x0) + sq(s.y - y0)), 20.0f, l, r) == CTL_RUNNING && steps++ < 6000) {
      float hl, hr; headingHold(s.hdg, 90, l, hl, hr);   // hold the shift heading
      simStep(s, hl, hr);
    }
    coast(s);
    while (turnStep(s.hdg, 180, s.rate, l, r) == CTL_RUNNING && steps++ < 9000) simStep(s, l, r);
    coast(s);
    float shift = s.y;   // lateral offset between the two lanes
    minS = min(minS, shift); maxS = max(maxS, shift);
    worst = max(worst, fabs(shift - 20.0f));
    if (fabs(shift - 20.0f) <= 2.0f) pass++;
  }
  Serial.print(F("Lane shift: ")); Serial.print(pass); Serial.print(F(" of 10 within 20 +- 2 cm, range "));
  Serial.print(minS, 2); Serial.print(F(" to ")); Serial.print(maxS, 2);
  Serial.println(pass == 10 ? F(" cm  PASS") : F(" cm  FAIL"));
  return pass == 10;
}

void runAll() {
  Serial.println(F("\n--- UT3 controller checks ---"));
  bool ok = sweepCheck();
  ok &= turnCheck(90); ok &= turnCheck(180); ok &= shiftCheck();
  Serial.println(ok ? F("UT3 overall: PASS") : F("UT3 overall: FAIL"));
}

void help() { Serial.println(F("a all checks | s sweep | t turns | l lane shifts | ? help")); }

void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis(); while (!Serial && millis() - t0 < 2000) {}
  randomSeed(analogRead(A11));
  Serial.println(F("\nUT3 wheel-command log (M1), simulated inputs"));
  help();
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case 'a': runAll(); break;
      case 's': sweepCheck(); break;
      case 't': turnCheck(90); turnCheck(180); break;
      case 'l': shiftCheck(); break;
      case '?': help(); break;
      case '\n': case '\r': case ' ': break;
      default: Serial.println(F("unknown command, ? for help"));
    }
  }
}
