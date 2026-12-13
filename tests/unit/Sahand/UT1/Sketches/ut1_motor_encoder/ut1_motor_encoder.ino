// SYSC 4805 Team Cerulean - UT1: motor handler + wheel encoders (owner M1)
// Board: Arduino Due (Programming Port). Serial Monitor 115200, line ending "Newline".
// Requirements: R1, R10. Pass (Table 9): speed 22-25 cm/s on 10 of 10 runs, never over 25;
// encoder speed within +-1 cm/s of the stopwatch; invalid command returns an error code;
// first encoder pulse within 500 ms of the start command.
//
// SAFETY: 'f' and 'g' move the robot. Use 'x' (or any key during a run) to stop.
//
// Wiring (verified 2026-11-18 with hw_check):
//   Left motors  PWM D6, DIR D4    Right motors PWM D7, DIR D5    (DIR HIGH = forward)
//   Left encoder D2, right encoder D3 (encoders powered from 3.3 V)
//   D13 (on-board LED) indicates the encoder's 2 m segment. Use the physical floor marks
//   to time the independent stopwatch measurement.
//
// Commands:
//   g        timed run: 50 cm run-up, 2 m measured segment, 30 cm run-out.
//            The first tape strip spans 30-50 cm. Start the stopwatch when the robot's front
//            crosses the 50 cm edge. Stop at the 250 cm mark, then enter the time with 's'.
//   s <sec>  compare the stopwatch speed with the completed run's encoder speed
//   f        first-pulse test: start from rest and time the command -> first encoder edge
//   v <x>    set the speed target in cm/s (0-25). Outside that range the handler returns
//            MOTOR_ERR_RANGE and the target is not changed (UT1 invalid-command check)
//   i        send a set of invalid commands and print the status code returned for each
//   e        print encoder counts and speeds      x  stop      ?  help
//   p        toggle a log during runs (every 100 ms: time, ramp target, left/right speed and duty)
//   t <x>    fixed steering trim in cm/s (+ if the robot curves right, - if left). No feedback, so it
//            cannot weave. Find the value that makes it drive straight, then keep it for the runs.
//   z        zero the encoder counts; then e shows edges, wheel turns and cm per side since z
//            (encoder check: turn each rear wheel exactly 10 turns by hand -> 200 edges)
//   h        toggle heading hold (default OFF in UT1): the IMU keeps the robot straight. Still being
//            tuned (j 0.8 made it weave on 2026-11-19); belongs to U3/I1, not needed for the UT1 speed test
//   k <g>    heading hold P gain in cm/s per degree (default 0.5); lower it if the robot weaves
//   j <g>    heading hold I gain (default 0.4); raise it if the robot keeps pulling to one side
//   y        flip the gyro sign (only if a run aborts with "heading error > 25 deg")
//   c <cm>   calibration run only: measured front-edge travel from start to full stop.
//            Measure after coasting ends. Use a fresh timed run to validate the new calibration.
//
// Heading hold: the robot stands still 0.5 s at the start of each run for the gyro bias, then the
// heading error e (deg, CCW positive) sets left = v + c and right = v - c, with c = 0.5*e + 0.4*integral(e)
// (max +-6 cm/s). Yaw is measured about the 'up' axis found by the accelerometer, so any IMU mounting works.
//
// Robot speed = mean of the two wheel speeds (R10: "the robot's speed, measured using wheel
// encoders"). The run passes on the robot speed; the highest single-wheel speed is printed too.
//
// Non-blocking: no delay() or pulseIn() in loop(). Every handler returns a status code (R16).

#include <Wire.h>

// ---------------- configuration ----------------
const uint8_t PWM_L = 6, DIR_L = 4, PWM_R = 7, DIR_R = 5;
const uint8_t ENC_L = 2, ENC_R = 3, PIN_SEGMENT_LED = 13;

const float WHEEL_DIAM_CM  = 6.0f;   // measured ~6.0 cm on 2026-11-19 (matches Lab 3)
const uint8_t EDGES_PER_REV = 20;    // 10-slot disc, both edges counted
float wheelDiamCm = WHEEL_DIAM_CM;  // can be corrected at run time with 'c <cm>'
float cmPerEdge = 3.14159265f * WHEEL_DIAM_CM / EDGES_PER_REV;
// Encoder filter (from the Nov 19 hw_check tests): motor noise gave 2-3x extra interrupts, even at full
// duty. An edge counts only if >= 10 ms after the last counted edge AND the pin level really changed.
// At the 25 cm/s cap real edges are ~38 ms apart, so 10 ms is safe.
const uint32_t ENC_DEBOUNCE_US = 10000;

const float SPEED_CAP_CMS   = 25.0f;  // R10
const float DEFAULT_TARGET  = 23.5f;
// Speed controller (tune on the floor): duty = FF * target + KP * error + KI * integral
const float FF_DUTY_PER_CMS = 6.0f;
const float KP = 4.0f, KI = 6.0f;
const uint32_t CTRL_PERIOD_MS = 20;
const float RAMP_CMS_PER_S = 30.0f;  // soft start: target rises 0 -> 23.5 cm/s in ~0.8 s (no overshoot)
const float RUNUP_CM = 50.0f, SEGMENT_CM = 200.0f;
const float HOLD_MAX_CMS = 6.0f;      // most correction per side (cm/s)
const float HOLD_I_MAX_CMS = 5.0f;    // most of that from the integral term
float holdKp = 0.5f;   // heading hold P gain (cm/s per deg). Tune with 'k <gain>'
float holdKi = 0.4f;   // heading hold I gain (cm/s per deg*s): removes the steady pull to one side. 'j <gain>'
const float ENC_BAL_K = 0.5f;   // fallback without IMU: cm/s of correction per cm of left/right distance difference
const float HOLD_ABORT_DEG = 25.0f;               // safety: a wrong gyro sign makes the error grow
const uint32_t GYRO_CAL_MS = 500, GYRO_PERIOD_US = 5000;
const uint32_t IMU_I2C_HZ = 100000;               // standard-mode clock for the robot's wiring
const float RUNOUT_CM = 30.0f;   // keeps driving past the encoder's timed segment

// ---------------- status codes ----------------
enum MotorStatus : uint8_t { MOTOR_OK, MOTOR_ERR_RANGE, MOTOR_ERR_ARG, MOTOR_ERR_NO_ENCODER };
const char* motorStatusName(MotorStatus s) {
  switch (s) { case MOTOR_OK: return "MOTOR_OK"; case MOTOR_ERR_RANGE: return "MOTOR_ERR_RANGE";
               case MOTOR_ERR_ARG: return "MOTOR_ERR_ARG"; default: return "MOTOR_ERR_NO_ENCODER"; }
}

// ---------------- encoders ----------------
volatile uint32_t encCount[2] = {0, 0}, encLastUs[2] = {0, 0};
volatile uint32_t edgeTimes[2][16];
volatile uint8_t edgeIdx[2] = {0, 0}, encLevel[2] = {2, 2};
volatile uint32_t spikeRejects[2] = {0, 0};   // interrupts rejected because the pin went back (noise)
// Nov 19 floor test: motor-noise spikes read mid-spike were counted as edges (bursts of 10-17 ms gaps).
// Now the pin is read 3 times over ~20 us and the majority level is used: a real edge stays at its
// new level, a short spike has already gone back, so it is ignored.
void encEdge(uint8_t s) {
  uint32_t t = micros();
  if (t - encLastUs[s] < ENC_DEBOUNCE_US) return;                      // too soon after the last edge
  uint8_t pin = s ? ENC_R : ENC_L, highs = 0;
  for (uint8_t k = 0; k < 3; k++) { delayMicroseconds(7); highs += digitalRead(pin); }
  uint8_t lv = highs >= 2 ? HIGH : LOW;
  if (lv == encLevel[s]) { spikeRejects[s]++; return; }                // level did not really change
  encLastUs[s] = t; encLevel[s] = lv; encCount[s]++;
  edgeTimes[s][edgeIdx[s]] = t; edgeIdx[s] = (edgeIdx[s] + 1) & 15;
}
void isrL() { encEdge(0); }
void isrR() { encEdge(1); }

uint32_t encRead(uint8_t s) { noInterrupts(); uint32_t n = encCount[s]; interrupts(); return n; }
// Speed over the last 8 edge intervals (cm/s). An even number of intervals, so the unequal widths of
// slots and bars (both edges are counted) cancel out. 0 if stopped.
float wheelSpeed(uint8_t s) {
  noInterrupts();
  uint8_t i = edgeIdx[s];
  uint32_t newest = edgeTimes[s][(i + 15) & 15], oldest = edgeTimes[s][(i + 7) & 15], last = encLastUs[s], n = encCount[s];
  interrupts();
  if (n < 9 || micros() - last > 300000UL || newest == oldest) return 0;
  return 8 * cmPerEdge / ((newest - oldest) / 1e6f);
}

// ---------------- IMU heading (MinIMU-9 v5, LSM6DS33 gyro z) ----------------
uint8_t imuAddr = 0x6B;
bool imuOk = false, holdOn = false;   // OFF by default for UT1 (speed test); 'h' turns it on for U3/I1 tuning
int yawSign = 1;                     // manual override only ('y'); the up-axis projection already gives CCW positive
float holdInteg = 0, corrSum = 0; uint32_t corrN = 0;
float trimCms = 0;      // fixed steering trim ('t'): + slows the left / speeds the right, so the robot turns LEFT
uint32_t zeroCount[2] = {0, 0};   // 'z' reference for the encoder check   // heading I term; average correction for the report
float gyroBias = 0, yawDeg = 0, holdCorr = 0;
double biasSum = 0; uint32_t biasN = 0, lastGyroUs = 0;
uint32_t imuFails = 0; uint8_t imuFailRow = 0;   // gyro reads that failed during the run
uint8_t imuLastTxStatus = 0, imuLastRxBytes = 0;

bool imuInit() {
  const uint8_t addrs[2] = {0x6B, 0x6A};
  for (uint8_t a : addrs) {
    Wire.beginTransmission(a); Wire.write(0x0F);
    if (Wire.endTransmission(false) != 0) continue;
    if (Wire.requestFrom(a, (uint8_t)1) != 1 || Wire.read() != 0x69) continue;   // WHO_AM_I
    imuAddr = a;
    Wire.beginTransmission(a); Wire.write(0x10); Wire.write(0x80); Wire.endTransmission();   // CTRL1_XL 1.66 kHz, 2 g
    Wire.beginTransmission(a); Wire.write(0x11); Wire.write(0x80); Wire.endTransmission();   // CTRL2_G 1.66 kHz, 245 dps
    Wire.beginTransmission(a); Wire.write(0x12); Wire.write(0x04); Wire.endTransmission();   // CTRL3_C auto-increment
    return true;
  }
  return false;
}
// Mounting-independent yaw: at start-up the accelerometer gives the 'up' direction in the sensor's own
// axes (at rest it reads +1 g pointing up). The robot's yaw rate (CCW positive, seen from above) is the
// gyro vector projected on that axis, so the IMU can be mounted flat, upside down, tilted or on its side.
float upVec[3] = {0, 0, 1};
bool readVec(uint8_t reg, float scale, float v[3]) {
  Wire.beginTransmission(imuAddr); Wire.write(reg);
  imuLastTxStatus = Wire.endTransmission(false);
  imuLastRxBytes = 0;
  if (imuLastTxStatus != 0) return false;
  imuLastRxBytes = Wire.requestFrom(imuAddr, (uint8_t)6);
  if (imuLastRxBytes != 6) return false;
  for (uint8_t k = 0; k < 3; k++) {
    uint8_t lo = Wire.read();
    uint8_t hi = Wire.read();
    v[k] = (int16_t)(lo | (hi << 8)) * scale;
  }
  return true;
}
bool imuOrientationCheck() {
  uint32_t t = millis(); while (millis() - t < 30) {}   // let the first samples arrive (setup only)
  float sum[3] = {0, 0, 0}, a[3]; int n = 0;
  for (int k = 0; k < 20; k++) if (readVec(0x28, 0.000061f, a)) { for (int i = 0; i < 3; i++) sum[i] += a[i]; n++; }   // OUTX_L_XL
  if (n < 10) { Serial.println(F("IMU accel read failed: heading hold off")); return false; }
  float mag = sqrt(sq(sum[0]) + sq(sum[1]) + sq(sum[2])) / n;
  if (mag < 0.8f || mag > 1.2f) { Serial.print(F("IMU accel |a| = ")); Serial.print(mag, 2); Serial.println(F(" g (robot moving?): heading hold off")); return false; }
  for (int i = 0; i < 3; i++) upVec[i] = sum[i] / n / mag;
  Serial.print(F("IMU up axis (sensor x y z) = ")); Serial.print(upVec[0], 2); Serial.print(' '); Serial.print(upVec[1], 2);
  Serial.print(' '); Serial.print(upVec[2], 2); Serial.println(F("  -> yaw measured about this axis (any mounting works)"));
  return true;
}
// yaw rate in deg/s, CCW positive (name kept from the earlier version)
bool gyroZ(float& dps) {
  float g[3];
  if (!readVec(0x22, 0.00875f, g)) return false;   // OUTX_L_G
  dps = g[0] * upVec[0] + g[1] * upVec[1] + g[2] * upVec[2];
  return true;
}

// ---------------- motor handler ----------------
float targetCms = DEFAULT_TARGET;
float rampCms = 0;                 // ramped setpoint actually used by the controller
float integ[2] = {0, 0};
int lastDuty[2] = {0, 0};
bool driving = false;
uint32_t startCount[2] = {0, 0};   // encoder counts at the start of a run

void setDuty(uint8_t side, int duty) {   // -255..255
  duty = constrain(duty, -255, 255);
  digitalWrite(side ? DIR_R : DIR_L, duty >= 0 ? HIGH : LOW);
  analogWrite(side ? PWM_R : PWM_L, abs(duty));
}
void motorStop() { setDuty(0, 0); setDuty(1, 0); integ[0] = integ[1] = 0; rampCms = 0; lastDuty[0] = lastDuty[1] = 0; driving = false; }

MotorStatus motorSetTarget(float cms) {
  if (isnan(cms)) return MOTOR_ERR_ARG;
  if (cms < 0 || cms > SPEED_CAP_CMS) return MOTOR_ERR_RANGE;
  targetCms = cms;
  return MOTOR_OK;
}

// Closed-loop speed control, called every CTRL_PERIOD_MS while driving.
MotorStatus motorControlStep(float dt) {
  rampCms = min(targetCms, rampCms + RAMP_CMS_PER_S * dt);   // soft start
  // heading hold: turned left (yaw > 0) -> left side faster, right side slower
  if (holdOn && imuOk) {
    if (driving) holdInteg = constrain(holdInteg + holdKi * yawDeg * dt, -HOLD_I_MAX_CMS, HOLD_I_MAX_CMS);
    holdCorr = constrain(holdKp * yawDeg + holdInteg, -HOLD_MAX_CMS, HOLD_MAX_CMS);
  }
  else if (holdOn && driving) {   // no IMU: keep both sides' distances equal (left ahead -> slow left)
    float dL = (encRead(0) - startCount[0]) * cmPerEdge, dR = (encRead(1) - startCount[1]) * cmPerEdge;
    holdCorr = constrain(-ENC_BAL_K * (dL - dR), -HOLD_MAX_CMS, HOLD_MAX_CMS);
  } else holdCorr = 0;
  float trimNow = targetCms > 0 ? 0.5f * trimCms * rampCms / targetCms : 0;   // scales up with the soft start
  // keep the full left/right difference: if one side would pass the 25 cm/s cap, lower both sides
  float tgt[2] = { rampCms + holdCorr - trimNow, rampCms - holdCorr + trimNow };
  float over = max(tgt[0], tgt[1]) - SPEED_CAP_CMS;
  if (over > 0) { tgt[0] -= over; tgt[1] -= over; }
  tgt[0] = max(tgt[0], 0.0f); tgt[1] = max(tgt[1], 0.0f);
  for (uint8_t s = 0; s < 2; s++) {
    float v = wheelSpeed(s);
    float err = tgt[s] - v;
    // anti-windup: integrate only once the speed estimate is valid (it reads 0 for the first 9 edges)
    if (v > 0) integ[s] = constrain(integ[s] + err * dt, -20.0f, 20.0f);
    float duty = FF_DUTY_PER_CMS * tgt[s] + KP * err + KI * integ[s];
    if (v > SPEED_CAP_CMS - 0.3f) duty *= 0.85f;   // cap guard: back off before 25 cm/s
    lastDuty[s] = (int)constrain(duty, 0.0f, 255.0f);
    setDuty(s, lastDuty[s]);
  }
  return MOTOR_OK;
}

// ---------------- test procedures ----------------
enum Mode : uint8_t { M_IDLE, M_CAL, M_RUN, M_FIRST };
Mode mode = M_IDLE;
uint32_t ctrlLast = 0, modeStartMs = 0, firstCmdUs = 0;
float segStartCm = 0, maxSpeed = 0, minSpeed = 99, maxWheel = 0;
float fullRunPeakCms = 0;
float lastEncoderAverageCms = 0;
bool timedRunCompleted = false;
bool logOn = false; uint32_t lastLogMs = 0;
// snapshot taken when the highest single-wheel speed is recorded: which wheel, when, and the edge times
uint8_t peakSide = 0; uint32_t peakMs = 0; float peakD = 0; uint32_t peakEdges[16]; uint8_t peakIdx = 0;
uint32_t segStartMs = 0;
bool inSegment = false, segDone = false;
float runoutEndCm = 0;
int runNo = 0;

float distanceCm() {
  return ((encRead(0) - startCount[0]) + (encRead(1) - startCount[1])) * 0.5f * cmPerEdge;
}

void beginDriving();   // defined below

void startRun() {
  if (mode != M_IDLE) return;
  timedRunCompleted = false;
  startCount[0] = encRead(0); startCount[1] = encRead(1);
  maxSpeed = 0; minSpeed = 99; maxWheel = 0; inSegment = false; segDone = false; rampCms = 0; lastLogMs = 0;
  fullRunPeakCms = 0;
  noInterrupts(); spikeRejects[0] = spikeRejects[1] = 0; interrupts();
  runNo++;
  Serial.print(F("\nRun ")); Serial.print(runNo); Serial.print(F(": target "));
  Serial.print(targetCms, 1);
  Serial.print(F(" cm/s. Stopwatch floor marks (cm from start): "));
  Serial.print(RUNUP_CM, 0); Serial.print(F(" and ")); Serial.println(RUNUP_CM + SEGMENT_CM, 0);
  if (trimCms != 0) { Serial.print(F("  steering trim ")); Serial.print(trimCms, 1); Serial.println(F(" cm/s")); }
  yawDeg = 0; holdCorr = 0; holdInteg = 0; corrSum = 0; corrN = 0; imuFails = 0; imuFailRow = 0;
  if (holdOn && !imuOk) {   // try to get the IMU back (it may have been re-plugged)
    imuOk = imuInit() && imuOrientationCheck();
  }
  if (holdOn && imuOk) {   // stand still 0.5 s for the gyro bias, then drive
    biasSum = 0; biasN = 0; lastGyroUs = micros(); modeStartMs = millis(); mode = M_CAL;
    Serial.println(F("  keep still 0.5 s (gyro bias)..."));
  } else {
    Serial.println(holdOn ? F("  no IMU: straightness from equal left/right encoder distance") : F("  heading hold OFF"));
    beginDriving();
  }
}

void beginDriving() {
  driving = true; mode = M_RUN; modeStartMs = ctrlLast = millis(); lastGyroUs = micros();
}

void serviceCal(uint32_t now) {
  if (micros() - lastGyroUs < GYRO_PERIOD_US) return;
  lastGyroUs = micros();
  float g;
  if (!gyroZ(g)) { imuOk = false; Serial.println(F("  IMU read failed: driving without heading hold")); beginDriving(); return; }
  biasSum += g; biasN++;
  if (now - modeStartMs >= GYRO_CAL_MS) {
    gyroBias = biasSum / biasN;
    Serial.print(F("  gyro bias ")); Serial.print(gyroBias, 2); Serial.println(F(" dps, heading hold ON"));
    beginDriving();
  }
}

// integrate the heading at 200 Hz while driving
void updateYaw() {
  uint32_t nowUs = micros();
  if (nowUs - lastGyroUs < GYRO_PERIOD_US) return;
  float dt = (nowUs - lastGyroUs) / 1e6f; lastGyroUs = nowUs;
  float g;
  if (gyroZ(g)) { yawDeg += yawSign * (g - gyroBias) * dt; imuFailRow = 0; return; }
  imuFails++;
  if (++imuFailRow >= 3) {   // IMU gone: never steer on a frozen heading
    imuOk = false; holdCorr = 0;
    Serial.print(F("  IMU stopped answering at "));
    Serial.print((millis() - modeStartMs) / 1000.0f, 2);
    Serial.print(F(" s, yaw ")); Serial.print(yawDeg, 1);
    Serial.print(F(" deg | I2C TX status ")); Serial.print(imuLastTxStatus);
    Serial.print(F(", RX bytes ")); Serial.print(imuLastRxBytes);
    Serial.println(F("/6 | switched to encoder steering"));
  }
}

void serviceRun(uint32_t now) {
  if (holdOn && imuOk) {
    updateYaw();
    if (fabs(yawDeg) > HOLD_ABORT_DEG) {
      motorStop(); digitalWrite(PIN_SEGMENT_LED, LOW); mode = M_IDLE;
      Serial.print(F("  ABORTED: heading error ")); Serial.print(yawDeg, 1);
      Serial.println(F(" deg > 25. If it spun the wrong way, type y (flip gyro sign) and run again."));
      return;
    }
  }
  if (now - ctrlLast >= CTRL_PERIOD_MS) { motorControlStep((now - ctrlLast) / 1000.0f); ctrlLast = now; }
  float d = distanceCm();
  const float vl = wheelSpeed(0);
  const float vr = wheelSpeed(1);
  const float v = 0.5f * (vl + vr);
  fullRunPeakCms = max(fullRunPeakCms, v);
  if (logOn && now - lastLogMs >= 100) {
    lastLogMs = now;
    Serial.print(F("  t ")); Serial.print((now - modeStartMs) / 1000.0f, 1); Serial.print(F(" s  d ")); Serial.print(d, 0);
    Serial.print(F(" cm  ramp ")); Serial.print(rampCms, 1); Serial.print(F("  vL ")); Serial.print(vl, 1);
    Serial.print(F("  vR ")); Serial.print(vr, 1); Serial.print(F("  duty ")); Serial.print(lastDuty[0]);
    Serial.print('/'); Serial.print(lastDuty[1]); Serial.print(F("  yaw ")); Serial.print(yawDeg, 1);
    Serial.print(F("  corr ")); Serial.print(holdCorr, 1); Serial.println(inSegment ? F("  [segment]") : F(""));
  }
  if (!inSegment && !segDone && d >= RUNUP_CM) {
    inSegment = true; segStartCm = d; segStartMs = now; digitalWrite(PIN_SEGMENT_LED, HIGH);
  }
  if (inSegment) {
    maxSpeed = max(maxSpeed, v);
    if (max(vl, vr) > maxWheel) {
      maxWheel = max(vl, vr); peakSide = vr > vl ? 1 : 0; peakMs = now - segStartMs; peakD = d - segStartCm;
      noInterrupts(); for (uint8_t k = 0; k < 16; k++) peakEdges[k] = edgeTimes[peakSide][k]; peakIdx = edgeIdx[peakSide]; interrupts();
    }
    minSpeed = min(minSpeed, v);
    corrSum += holdCorr; corrN++;
    if (d - segStartCm >= SEGMENT_CM) {
      float t = (now - segStartMs) / 1000.0f;
      float vAvg = (d - segStartCm) / t;
      lastEncoderAverageCms = vAvg;
      digitalWrite(PIN_SEGMENT_LED, LOW); inSegment = false; segDone = true; runoutEndCm = d + RUNOUT_CM;   // run-out
      Serial.print(F("  segment ")); Serial.print(d - segStartCm, 1); Serial.print(F(" cm in "));
      Serial.print(t, 2); Serial.print(F(" s -> encoder speed ")); Serial.print(vAvg, 2);
      Serial.print(F(" cm/s; robot speed max ")); Serial.print(maxSpeed, 2); Serial.print(F(" min "));
      Serial.print(minSpeed, 2); Serial.print(F(" cm/s; highest single wheel ")); Serial.print(maxWheel, 2); Serial.println(F(" cm/s"));
      Serial.print(F("  highest wheel speed: ")); Serial.print(peakSide ? F("right") : F("left"));
      Serial.print(F(" at ")); Serial.print(peakMs / 1000.0f, 2); Serial.print(F(" s / ")); Serial.print(peakD, 0);
      Serial.print(F(" cm into the segment; last 15 edge gaps (ms, oldest first):"));
      for (uint8_t k = 1; k < 16; k++) {
        uint32_t a = peakEdges[(peakIdx + k - 1) & 15], b = peakEdges[(peakIdx + k) & 15];
        Serial.print(' '); Serial.print((b - a) / 1000.0f, 1);
      }
      Serial.println();
      Serial.print(F("  noise spikes rejected: left ")); Serial.print(spikeRejects[0]); Serial.print(F(", right ")); Serial.println(spikeRejects[1]);
      bool pass = vAvg >= 22.0f && vAvg <= SPEED_CAP_CMS && maxSpeed <= SPEED_CAP_CMS;
      Serial.println(pass ? F("  Segment encoder speed and cap: PASS") : F("  Segment encoder speed and cap: FAIL"));
    }
  }
  if (segDone && d >= runoutEndCm) {
    motorStop(); mode = M_IDLE;
    timedRunCompleted = true;
    Serial.print(F("  Full-run encoder peak (run-up through run-out): "));
    Serial.print(fullRunPeakCms, 2);
    Serial.println(fullRunPeakCms <= SPEED_CAP_CMS ? F(" cm/s  PASS (<= 25)") : F(" cm/s  FAIL (> 25)"));
    Serial.print(F("  stopped after the 30 cm run-out. Encoder distance ")); Serial.print(d, 1);
    Serial.print(F(" cm, final heading ")); Serial.print(yawDeg, 1); Serial.print(F(" deg, IMU read failures "));
    Serial.print(imuFails); Serial.println(F("."));
    if (corrN) { Serial.print(F("  average heading correction ")); Serial.print(corrSum / corrN, 2);
                 Serial.println(F(" cm/s (+ = left side sped up). Near 6 = the robot pulls harder than the hold can correct.")); }
    Serial.println(F("  Timed run: enter s <stopwatch seconds>. Separate calibration run: once fully stopped, enter c <measured cm>."));
    return;
  }
  if (now - modeStartMs > 20000UL) {   // safety: no encoder movement or runaway
    motorStop(); digitalWrite(PIN_SEGMENT_LED, LOW); mode = M_IDLE;
    Serial.print(F("  aborted after 20 s: ")); Serial.println(motorStatusName(MOTOR_ERR_NO_ENCODER));
  }
}

void startFirstPulse() {
  if (mode != M_IDLE) return;
  timedRunCompleted = false;
  startCount[0] = encRead(0); startCount[1] = encRead(1);
  firstCmdUs = micros(); modeStartMs = millis();
  setDuty(0, (int)(FF_DUTY_PER_CMS * targetCms)); setDuty(1, (int)(FF_DUTY_PER_CMS * targetCms));
  mode = M_FIRST;
}
void serviceFirstPulse(uint32_t now) {
  bool moved = encRead(0) != startCount[0] || encRead(1) != startCount[1];
  if (moved) {
    // loop() polls every few microseconds, so the latest edge time is the first edge
    uint32_t dtUs = 0xFFFFFFFFUL;
    noInterrupts();
    if (encCount[0] != startCount[0]) dtUs = min(dtUs, encLastUs[0] - firstCmdUs);
    if (encCount[1] != startCount[1]) dtUs = min(dtUs, encLastUs[1] - firstCmdUs);
    interrupts();
    motorStop(); mode = M_IDLE;
    float ms = dtUs / 1000.0f;
    Serial.print(F("First encoder pulse after ")); Serial.print(ms, 1); Serial.print(F(" ms  "));
    Serial.println(ms <= 500 ? F("PASS (<= 500 ms)") : F("FAIL"));
  } else if (now - modeStartMs > 1500) {
    motorStop(); mode = M_IDLE;
    Serial.print(F("No encoder pulse within 1.5 s: ")); Serial.println(motorStatusName(MOTOR_ERR_NO_ENCODER));
  }
}

void invalidCommandCheck() {
  const float bad[] = {-5.0f, 30.0f, 25.1f, NAN};
  Serial.println(F("\nInvalid command check (target must stay unchanged):"));
  for (float b : bad) {
    MotorStatus st = motorSetTarget(b);
    Serial.print(F("  v ")); Serial.print(b, 1); Serial.print(F(" -> ")); Serial.print(motorStatusName(st));
    Serial.println(st != MOTOR_OK ? F("  PASS") : F("  FAIL"));
  }
  Serial.print(F("  target is still ")); Serial.print(targetCms, 1); Serial.println(F(" cm/s"));
}

// 'c <cm>': measured travel vs encoder travel of the last run -> effective wheel diameter
void calibrateFromRun(float measuredCm) {
  if (!timedRunCompleted || mode != M_IDLE) {
    Serial.println(F("complete a calibration run (g) first, then c <measured cm>"));
    return;
  }
  noInterrupts();
  uint32_t lastLeft = encLastUs[0], lastRight = encLastUs[1];
  uint32_t countL = encCount[0], countR = encCount[1];
  interrupts();
  uint32_t now = micros();
  if (now - lastLeft < 500000UL || now - lastRight < 500000UL) {
    Serial.println(F("Wait for the robot to stop completely before calibrating."));
    return;
  }
  float enc = ((countL - startCount[0]) + (countR - startCount[1])) * 0.5f * cmPerEdge;
  if (enc < 50) { Serial.println(F("Encoder travel too short for calibration.")); return; }
  float ratio = measuredCm / enc;
  if (ratio < 0.7f || ratio > 1.3f) { Serial.println(F("ratio outside 0.7-1.3: check the measurement")); return; }
  float old = wheelDiamCm;
  wheelDiamCm *= ratio; cmPerEdge = 3.14159265f * wheelDiamCm / EDGES_PER_REV;
  timedRunCompleted = false;
  Serial.print(F("encoder ")); Serial.print(enc, 1); Serial.print(F(" cm, measured ")); Serial.print(measuredCm, 1);
  Serial.print(F(" cm -> effective wheel diameter ")); Serial.print(wheelDiamCm, 2); Serial.print(F(" cm (was "));
  Serial.print(old, 2); Serial.println(F(")."));
  Serial.println(F("Applied until reset. To keep it, put this value in WHEEL_DIAM_CM / common.h CFG_WHEEL_DIAM_CM."));
  Serial.println(F("Start a fresh timed run with g before using s to validate the calibration."));
}

void compareStopwatch(float seconds) {
  if (!timedRunCompleted || mode != M_IDLE) {
    Serial.println(F("Complete a timed run (g) before entering s <stopwatch seconds>."));
    return;
  }
  float stopwatchCms = SEGMENT_CM / seconds;
  float difference = lastEncoderAverageCms - stopwatchCms;
  if (!isfinite(stopwatchCms)) {
    Serial.println(F("usage: s <stopwatch seconds>"));
    return;
  }
  Serial.print(F("Run ")); Serial.print(runNo);
  Serial.print(F(" | Encoder ")); Serial.print(lastEncoderAverageCms, 2);
  Serial.print(F(" cm/s | Stopwatch ")); Serial.print(stopwatchCms, 2);
  Serial.print(F(" cm/s | Encoder minus stopwatch ")); Serial.print(difference, 2);
  Serial.println(F(" cm/s"));
  Serial.println(fabsf(difference) <= 1.0f ? F("Stopwatch agreement: PASS") : F("Stopwatch agreement: FAIL"));
}

bool readPositiveNumber(const String& argument, float& value) {
  const char* start = argument.c_str();
  char* end;
  value = strtof(start, &end);
  return end != start && *end == '\0' && isfinite(value) && value > 0;
}

void help() {
  Serial.println(F("g timed run | f first pulse | v <cm/s> set target | i invalid commands | e encoders | p run log"));
  Serial.println(F("s <seconds> stopwatch comparison | c <cm> calibrate from measured travel"));
  Serial.println(F("t <cm/s> steering trim | z / e encoder check | h heading hold | k <P> | j <I> | y flip gyro sign | x stop | ? help"));
}

// ---------------- command line ----------------
String line;
void handleLine(String cmd) {
  cmd.trim(); if (!cmd.length()) return;
  char c = cmd[0];
  switch (c) {
    case 'g': startRun(); break;
    case 'f': startFirstPulse(); break;
    case 'i': invalidCommandCheck(); break;
    case 'p': logOn = !logOn; Serial.println(logOn ? F("run log ON") : F("run log off")); break;
    case 'h': holdOn = !holdOn; Serial.println(holdOn ? (imuOk ? F("heading hold ON") : F("heading hold ON, but no IMU found")) : F("heading hold OFF")); break;
    case 'k': { String arg = cmd.substring(1); arg.trim(); float k = arg.toFloat();
                if (k < 0 || k > 3 || !arg.length()) { Serial.println(F("usage: k <gain 0-3>, e.g. k 0.3")); break; }
                holdKp = k; Serial.print(F("heading hold gain = ")); Serial.println(holdKp, 2); break; }
    case 'j': { String arg = cmd.substring(1); arg.trim(); float k = arg.toFloat();
                if (k < 0 || k > 3 || !arg.length()) { Serial.println(F("usage: j <gain 0-3>, e.g. j 0.4")); break; }
                holdKi = k; Serial.print(F("heading hold I gain = ")); Serial.println(holdKi, 2); break; }
    case 'y': yawSign = -yawSign; Serial.print(F("gyro sign now ")); Serial.println(yawSign); break;
    case 'c': {
      float measuredCm;
      if (readPositiveNumber(cmd.substring(1), measuredCm)) calibrateFromRun(measuredCm);
      else Serial.println(F("usage: c <measured cm>"));
      break;
    }
    case 's': {
      float seconds;
      if (readPositiveNumber(cmd.substring(1), seconds)) compareStopwatch(seconds);
      else Serial.println(F("usage: s <stopwatch seconds>"));
      break;
    }
    case 'x': motorStop(); mode = M_IDLE; digitalWrite(PIN_SEGMENT_LED, LOW); Serial.println(F("stopped")); break;
    case 'z': zeroCount[0] = encRead(0); zeroCount[1] = encRead(1);
              Serial.println(F("encoder counts zeroed: turn a rear wheel exactly 10 turns by hand, then e (expect 200)")); break;
    case 'e': {
      uint32_t l = encRead(0) - zeroCount[0], r = encRead(1) - zeroCount[1];
      Serial.print(F("since z: left ")); Serial.print(l); Serial.print(F(" edges (")); Serial.print(l / 20.0f, 2);
      Serial.print(F(" turns, ")); Serial.print(l * cmPerEdge, 1); Serial.print(F(" cm)   right ")); Serial.print(r);
      Serial.print(F(" edges (")); Serial.print(r / 20.0f, 2); Serial.print(F(" turns, ")); Serial.print(r * cmPerEdge, 1); Serial.println(F(" cm)"));
      Serial.print(F("speed L ")); Serial.print(wheelSpeed(0), 1); Serial.print(F("  R ")); Serial.println(wheelSpeed(1), 1);
      break;
    }
    case 't': { String arg = cmd.substring(1); arg.trim(); float t = arg.toFloat();
                if (!arg.length() || t < -6 || t > 6) { Serial.println(F("usage: t <cm/s, -6..6>; + if it curves RIGHT, - if it curves LEFT")); break; }
                trimCms = t; Serial.print(F("steering trim = ")); Serial.print(trimCms, 1);
                Serial.println(F(" cm/s (left side -half, right side +half)")); break; }
    case 'v': {
      String arg = cmd.substring(1); arg.trim();
      MotorStatus st = arg.length() ? motorSetTarget(arg.toFloat()) : MOTOR_ERR_ARG;
      Serial.print(motorStatusName(st)); Serial.print(F(", target ")); Serial.print(targetCms, 1); Serial.println(F(" cm/s"));
      break;
    }
    case '?': help(); break;
    default: Serial.println(F("unknown command, ? for help"));
  }
}

void setup() {
  pinMode(DIR_L, OUTPUT); pinMode(DIR_R, OUTPUT); pinMode(PIN_SEGMENT_LED, OUTPUT);
  motorStop();
  pinMode(ENC_L, INPUT_PULLUP); pinMode(ENC_R, INPUT_PULLUP);
  encLevel[0] = digitalRead(ENC_L); encLevel[1] = digitalRead(ENC_R);
  attachInterrupt(digitalPinToInterrupt(ENC_L), isrL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R), isrR, CHANGE);
  Serial.begin(115200);
  uint32_t t0 = millis(); while (!Serial && millis() - t0 < 2000) {}   // setup only
  Serial.println(F("\nUT1 motor + encoder test (M1)"));
  Serial.print(F("cm per encoder edge: ")); Serial.println(cmPerEdge, 3);
  Wire.begin();
  Wire.setClock(IMU_I2C_HZ);
  Serial.print(F("IMU I2C clock: ")); Serial.print(IMU_I2C_HZ / 1000); Serial.println(F(" kHz"));
  imuOk = imuInit() && imuOrientationCheck();
  Serial.println(imuOk ? F("IMU OK. Heading hold is OFF for UT1 (h turns it on)") : F("no usable IMU"));
  help();
}

void loop() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (mode != M_IDLE && ch != '\n' && ch != '\r') {   // any key stops a moving test
      motorStop(); mode = M_IDLE; digitalWrite(PIN_SEGMENT_LED, LOW); Serial.println(F("stopped")); line = ""; continue;
    }
    if (ch == '\n' || ch == '\r') { handleLine(line); line = ""; } else line += ch;
  }
  // A serial command can start a new phase and update its start time.
  const uint32_t now = millis();
  if (mode == M_RUN) serviceRun(now);
  else if (mode == M_CAL) serviceCal(now);
  else if (mode == M_FIRST) serviceFirstPulse(now);
}
