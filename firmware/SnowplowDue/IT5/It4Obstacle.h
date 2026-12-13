#pragma once
// IT4 ranged sensing: ultrasonic (front centre), two Sharp GP2Y0A51SK0F (left/right sides), fusion and
// closing-speed classification. Handlers are non-blocking and report status codes (R16).
// Sources: UT8 ultrasonic handler (Abdullah), UT11 Sharp handler (Greg), UT9 fusion rules (Abdullah).
// Written 2026-12-07 for IT4 (proposal Table 10: 10 static encounters, 10 moving-obstacle crossings).

// ---------------- Ultrasonic (UT8): TRIG D42, ECHO D43 (ECHO must be level-shifted to 3.3 V) ----------------
constexpr uint8_t IT4_US_TRIG = 42, IT4_US_ECHO = 43;
constexpr uint32_t IT4_US_CYCLE_MS = 65;
constexpr uint32_t IT4_US_TRIGGER_US = 12;
constexpr uint32_t IT4_US_MIN_ECHO_US = 100;
constexpr uint32_t IT4_US_TIMEOUT_US = 30000;
constexpr float IT4_US_PER_CM = 58.0f;
float it4UsCalA = 1.0f, it4UsCalB = 0.0f;  // UT8 linear calibration; not re-fitted for IT4

enum It4UsStatus : uint8_t { IT4_US_OK, IT4_US_WAITING, IT4_US_TIMEOUT, IT4_US_ERR_STUCK };
const char* it4UsName(It4UsStatus s) {
  switch (s) {
    case IT4_US_OK: return "US_OK";
    case IT4_US_WAITING: return "US_WAITING";
    case IT4_US_TIMEOUT: return "no target (no echo)";
    default: return "US_ERR_STUCK";
  }
}

volatile uint32_t it4PingUs = 0, it4EchoRiseUs = 0, it4EchoWidthUs = 0;
volatile bool it4EchoArmed = false, it4EchoDone = false, it4EchoStarted = false;
void it4EchoIsr() {
  if (!it4EchoArmed) return;
  const uint32_t now = micros();
  if (now - it4PingUs >= IT4_US_TIMEOUT_US) return;
  if (digitalRead(IT4_US_ECHO)) {
    if (!it4EchoStarted) { it4EchoRiseUs = now; it4EchoStarted = true; }
  } else if (it4EchoStarted) {
    const uint32_t width = now - it4EchoRiseUs;
    if (width < IT4_US_MIN_ECHO_US) {
      it4EchoStarted = false;
    } else {
      it4EchoWidthUs = width;
      it4EchoDone = true;
      it4EchoArmed = false;
    }
  }
}

It4UsStatus it4UsStatus = IT4_US_WAITING;
float it4UsCm = 0.0f;
uint32_t it4UsPingMs = 0, it4UsReadings = 0, it4UsReadingMs = 0;
uint32_t it4UsOk = 0, it4UsTimeouts = 0, it4UsStuck = 0;
bool it4UsWaiting = false;
// 2026-12-07 bench: with nothing in range this module holds ECHO HIGH for seconds (released ~2 times in 5 s) and reads
// normally again as soon as a target is in range (box at 31 cm). Holds over 10 s were seen too, so any HIGH = no target.
// Limitation: a disconnected ECHO line that floats HIGH looks like "no target"; only 'no valid reading since boot' blocks M.
constexpr uint32_t IT4_US_STUCK_MS = 10000;
uint32_t it4EchoHighSinceMs = 0, it4UsBusy = 0;

// Returns true when a new reading (valid or timeout) completed this call.
bool it4UsUpdate() {
  const uint32_t nowUs = micros(), nowMs = millis();
  if (it4UsWaiting) {
    const bool timedOut = nowUs - it4PingUs >= IT4_US_TIMEOUT_US;
    noInterrupts();
    const bool done = it4EchoDone;
    const uint32_t width = it4EchoWidthUs;
    if (done || timedOut) it4EchoArmed = false;
    interrupts();
    if (done) {
      it4UsWaiting = false;
      it4UsCm = it4UsCalA * (width / IT4_US_PER_CM) + it4UsCalB;
      it4UsStatus = IT4_US_OK;
      ++it4UsOk;
    } else if (timedOut) {
      it4UsWaiting = false;
      it4UsStatus = digitalRead(IT4_US_ECHO) ? IT4_US_ERR_STUCK : IT4_US_TIMEOUT;
      if (it4UsStatus == IT4_US_TIMEOUT) ++it4UsTimeouts; else ++it4UsStuck;
    } else {
      return false;
    }
    ++it4UsReadings;
    it4UsReadingMs = nowMs;
    return true;
  }
  if (nowMs - it4UsPingMs >= IT4_US_CYCLE_MS) {
    it4UsPingMs = nowMs;
    if (digitalRead(IT4_US_ECHO)) {
      // 2026-12-07: this module holds ECHO HIGH well past 65 ms when no echo returns (open space).
      // ECHO still HIGH at ping time = no target this cycle; only HIGH for > 500 ms straight is a fault.
      if (!it4EchoHighSinceMs) it4EchoHighSinceMs = nowMs;
      if (nowMs - it4EchoHighSinceMs > IT4_US_STUCK_MS) {
        it4UsStatus = IT4_US_TIMEOUT;   // logged as a long hold; still "no target", not a fault
        ++it4UsStuck;
      } else {
        it4UsStatus = IT4_US_TIMEOUT;
        ++it4UsBusy;
      }
      ++it4UsReadings;
      it4UsReadingMs = nowMs;
      return true;
    }
    it4EchoHighSinceMs = 0;
    digitalWrite(IT4_US_TRIG, HIGH);
    delayMicroseconds(IT4_US_TRIGGER_US);
    noInterrupts();
    it4EchoDone = it4EchoStarted = false;
    it4PingUs = micros();
    it4EchoArmed = true;
    digitalWrite(IT4_US_TRIG, LOW);
    interrupts();
    it4UsWaiting = true;
  }
  return false;
}

// ---------------- Sharp GP2Y0A51SK0F (UT11 model), 5 V supply ----------------
// Rear Sharp on A0, right Sharp on A1. The static AVOID test follows the box with the right Sharp.
constexpr uint8_t IT4_SHARP_PIN[2] = {A0, A1};
constexpr uint32_t IT4_SHARP_PERIOD_MS = 10;
// 18:0x refit with the TEST BOX ON THE FLOOR (as seen in a pass), ruler from the lens: 5/6/7/8 cm -> 1.071/0.912/0.741/0.604 V,
// 10 cm -> 0.505 V = same as no target (0.45-0.51 V). Fit d = 6.2213 / (V + 0.1549), residuals <= 0.2 cm over 5-8 cm.
// The held-box fit above read 8 cm at 0.70 V; on the floor the box returns less, so the usable range ends near 8 cm.
constexpr float IT4_RIGHT_SHARP_A = 6.2213f, IT4_RIGHT_SHARP_B = -0.1549f;
// Rear A0 box calibration: median voltages at 5/7/9 cm were 0.929/0.635/0.474 V.
// The independent 8 cm capture at 0.612 V estimates 7.24 cm. Report this fit as an estimate.
constexpr float IT4_REAR_SHARP_A = 5.12188f, IT4_REAR_SHARP_B = -0.09572f;
constexpr float IT4_REAR_SHARP_MIN_V = 0.469f, IT4_REAR_SHARP_MAX_V = 0.996f;
enum It4SharpStatus : uint8_t { IT4_SHARP_OK, IT4_SHARP_OUT_OF_RANGE, IT4_SHARP_ERR };
const char* it4SharpName(It4SharpStatus s) {
  return s == IT4_SHARP_OK ? "OK" : s == IT4_SHARP_OUT_OF_RANGE ? "no target" : "ERR";
}
float it4SharpV[2]{}, it4SharpCm[2]{}, it4SharpRawV[2]{};   // V and cm are median-filtered; RawV is the latest sample
constexpr uint8_t IT4_SHARP_MED_N = 5, IT4_SHARP_MED_STRIDE = 5, IT4_SHARP_HIST = IT4_SHARP_MED_N * IT4_SHARP_MED_STRIDE;
float it4SharpHist[2][IT4_SHARP_HIST]{};
uint8_t it4SharpHistHead = 0;
It4SharpStatus it4SharpSt[2] = {IT4_SHARP_ERR, IT4_SHARP_ERR};
uint32_t it4SharpMs = 0, it4SharpCount = 0;

It4SharpStatus it4SharpConvert(uint8_t i, float v, float& cm) {
  if (i == 0) {
    if (v > 3.2f) return IT4_SHARP_ERR;
    if (v < IT4_REAR_SHARP_MIN_V || v > IT4_REAR_SHARP_MAX_V) return IT4_SHARP_OUT_OF_RANGE;
    cm = IT4_REAR_SHARP_A / (v - IT4_REAR_SHARP_B);
    return IT4_SHARP_OK;
  }
  if (v < 0.05f || v > 3.2f) return IT4_SHARP_ERR;
  if (v - IT4_RIGHT_SHARP_B < 0.05f) return IT4_SHARP_OUT_OF_RANGE;
  cm = IT4_RIGHT_SHARP_A / (v - IT4_RIGHT_SHARP_B);
  if (cm < 2.0f || cm > 16.0f) return IT4_SHARP_OUT_OF_RANGE;
  return IT4_SHARP_OK;
}

// Returns true when a new Sharp sample was taken.
bool it4SharpUpdate() {
  const uint32_t now = millis();
  if (now - it4SharpMs < IT4_SHARP_PERIOD_MS) return false;
  it4SharpMs = now;
  ++it4SharpCount;
  for (uint8_t i = 0; i < 2; ++i) {
    const uint32_t adcMode = ADC->ADC_MR;
    if (i == 0) {
      // Let the rear ADC input settle after switching from A1 or the battery ADC channel.
      ADC->ADC_MR = (adcMode & ~ADC_MR_TRACKTIM_Msk) | ADC_MR_TRACKTIM(15);
      analogRead(IT4_SHARP_PIN[i]);
    }
    uint32_t sum = 0;
    for (uint8_t k = 0; k < 8; ++k) sum += analogRead(IT4_SHARP_PIN[i]);
    if (i == 0) ADC->ADC_MR = adcMode;
    it4SharpRawV[i] = (sum / 8.0f) * 3.3f / 4095.0f;
    // 2026-12-07 after S10: while the motors run, consecutive 50 ms readings jumped up to ~9 cm and dropped to
    // no-target. Median of 5 readings spaced 50 ms (250 ms window, ~2.3 cm of travel at 9 cm/s), taken on voltage
    // so dropouts count as far readings rather than being skipped.
    it4SharpHist[i][it4SharpHistHead] = it4SharpRawV[i];
    float w[IT4_SHARP_MED_N];
    uint8_t n = 0;
    for (uint8_t k = 0; k < IT4_SHARP_HIST; k += IT4_SHARP_MED_STRIDE) {
      if (k >= it4SharpCount) break;  // Only use samples collected since startup.
      const float v = it4SharpHist[i][(it4SharpHistHead + IT4_SHARP_HIST - k) % IT4_SHARP_HIST];
      if (i != 0 && v <= 0) continue;  // Preserve the right Sharp's existing zero-sample handling.
      uint8_t j = n++;
      while (j > 0 && w[j - 1] > v) { w[j] = w[j - 1]; --j; }
      w[j] = v;
    }
    it4SharpV[i] = n ? w[n / 2] : it4SharpRawV[i];
    it4SharpSt[i] = it4SharpConvert(i, it4SharpV[i], it4SharpCm[i]);
  }
  it4SharpHistHead = (it4SharpHistHead + 1) % IT4_SHARP_HIST;
  return true;
}

// ---------------- Closing-speed tracker on the ultrasonic (UT9 rules) ----------------
// Relative closing speed (cm/s, + = range shrinking) from a least-squares slope over the latest valid
// readings within IT4_NEAR_CM. Relative speed matches the proposal state machine: a driving robot YIELDs to
// anything closing inside 60 cm; an object that stays with |closing| <= 5 cm/s for 3 s is static (T10).
constexpr float IT4_NEAR_CM = 60.0f, IT4_CLOSING_CMS = 5.0f, IT4_STATIC_MS = 3000.0f;
constexpr uint8_t IT4_WIN = 5, IT4_MIN_FIT = 3;
float it4WinCm[IT4_WIN]{};
uint32_t it4WinMs[IT4_WIN]{};
uint8_t it4WinN = 0, it4WinHead = 0;
uint32_t it4FirstNearMs = 0;   // first reading inside 60 cm of the current sighting (0 = none)
uint32_t it4LastNearMs = 0;    // latest reading inside 60 cm

void it4TrackReset() { it4WinN = it4WinHead = 0; it4FirstNearMs = it4LastNearMs = 0; }

// Feed one completed ultrasonic reading. Returns true if the reading is inside 60 cm.
bool it4TrackFeed() {
  const bool near = it4UsStatus == IT4_US_OK && it4UsCm >= 2.0f && it4UsCm < IT4_NEAR_CM;
  if (!near) {
    // A miss or far reading breaks the sighting so stale samples cannot fake a slope.
    it4WinN = it4WinHead = 0;
    it4FirstNearMs = 0;
    return false;
  }
  if (!it4FirstNearMs) it4FirstNearMs = it4UsReadingMs;
  it4LastNearMs = it4UsReadingMs;
  it4WinCm[it4WinHead] = it4UsCm;
  it4WinMs[it4WinHead] = it4UsReadingMs;
  it4WinHead = (it4WinHead + 1) % IT4_WIN;
  if (it4WinN < IT4_WIN) ++it4WinN;
  return true;
}

// Least-squares closing speed over the window; valid only with IT4_MIN_FIT points.
bool it4ClosingSpeed(float& cms) {
  if (it4WinN < IT4_MIN_FIT) return false;
  float st = 0, sd = 0, stt = 0, std_ = 0;
  const uint32_t t0 = it4WinMs[(it4WinHead + IT4_WIN - it4WinN) % IT4_WIN];
  for (uint8_t k = 0; k < it4WinN; ++k) {
    const uint8_t idx = (it4WinHead + IT4_WIN - it4WinN + k) % IT4_WIN;
    const float t = (it4WinMs[idx] - t0) * 0.001f, d = it4WinCm[idx];
    st += t; sd += d; stt += t * t; std_ += t * d;
  }
  const float den = it4WinN * stt - st * st;
  if (den < 1e-6f) return false;
  cms = -(it4WinN * std_ - st * sd) / den;
  return true;
}

// ---------------- Fusion (UT9): front range from ToF and ultrasonic ----------------
// If valid ToF and ultrasonic readings of the same region differ by more than 10 cm, use the smaller.
// Returns 0 when no sensor has a valid target (distinct from a fault, which the handlers report).
float it4FrontCm(uint16_t tofLeftMm, uint16_t tofRightMm, const char** source) {
  float tof = 0;
  if (tofLeftMm) tof = tofLeftMm * 0.1f;
  if (tofRightMm && (!tof || tofRightMm * 0.1f < tof)) tof = tofRightMm * 0.1f;
  const bool usValid = it4UsStatus == IT4_US_OK && it4UsCm >= 2.0f && it4UsCm <= 400.0f;
  if (tof && usValid) {
    if (fabsf(tof - it4UsCm) > 10.0f) {
      *source = tof < it4UsCm ? "ToF (disagree >10 cm, smaller)" : "ultrasonic (disagree >10 cm, smaller)";
      return min(tof, it4UsCm);
    }
    *source = "ToF (agrees with ultrasonic)";
    return tof;
  }
  if (tof) { *source = "ToF only"; return tof; }
  if (usValid) { *source = "ultrasonic only"; return it4UsCm; }
  *source = "none";
  return 0;
}

void it4SetupInputs() {
  pinMode(IT4_US_TRIG, OUTPUT);
  digitalWrite(IT4_US_TRIG, LOW);
  pinMode(IT4_US_ECHO, INPUT);
  attachInterrupt(digitalPinToInterrupt(IT4_US_ECHO), it4EchoIsr, CHANGE);
}

void it4PrintSensors() {
  Serial.print("IT4 | ultrasonic ");
  Serial.print(it4UsName(it4UsStatus));
  if (it4UsStatus == IT4_US_OK) { Serial.print(' '); Serial.print(it4UsCm, 1); Serial.print(" cm"); }
  Serial.print(" | ok/timeout/no-echo hold/hold>10s "); Serial.print(it4UsOk); Serial.print('/');
  Serial.print(it4UsTimeouts); Serial.print('/'); Serial.print(it4UsBusy); Serial.print('/'); Serial.print(it4UsStuck);
  for (uint8_t i = 0; i < 2; ++i) {
    Serial.print(i == 0 ? " | Sharp back(A0) " : " | Sharp R(A1) ");
    Serial.print(it4SharpV[i], 3); Serial.print(" V ");
    if (i == 0 && it4SharpSt[i] == IT4_SHARP_OUT_OF_RANGE) {
      Serial.print("distance outside calibration");
    } else {
      Serial.print(it4SharpName(it4SharpSt[i]));
      if (it4SharpSt[i] == IT4_SHARP_OK) {
        Serial.print(i == 0 ? " ~" : " ");
        Serial.print(it4SharpCm[i], 1);
        Serial.print(" cm");
      }
    }
  }
  Serial.println();
}
