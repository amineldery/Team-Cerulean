// SYSC 4805 Team Cerulean - UT8: ultrasonic handler (owner M3)
// Board: Arduino Due (Programming Port). Serial Monitor 115200, line ending "Newline".
// Requirement: R7. Pass (Table 9): error at most +-2 cm up to 60 cm and +-5 cm up to 150 cm
// (10 distances from 10 to 150 cm, after a linear calibration); loop period under 20 ms with no
// blocking during 5 min with the motors running; a timeout is reported as invalid, never as 0 cm.
//
// Wiring (HC-SR04 style sensor, front centre, 8 cm high):
//   VCC -> 5 V, GND -> GND, TRIG -> D42
//   ECHO -> D43 through a divider or level shifter that keeps the Due input at or below 3.3 V.
//   Pin choices are ours; update Table 15 in the report if you wire them differently.
//
// Commands:
//   m <cm>        take 20 readings with a target at <cm> and log the error (do 10 distances)
//   k1 <cm>       calibration point 1: target at a known distance (e.g. 20 cm)
//   k2 <cm>       calibration point 2 (e.g. 120 cm). Sets the linear calibration a*d + b
//   M             toggle motors on at low duty (wheels OFF the table) for the 5 min noise test
//   l             print the loop period statistics (max must stay under 20 ms)
//   d             report echo edges from eight pings
//   p             compare interrupt capture and pulseIn on one ping with the motors off
//   t             toggle a live stream (5 Hz)      ?  help
// Timeout test: point the sensor at open space (> 4 m) or cover it; it must report US_TIMEOUT.
//
// The range handler uses an interrupt. Only the optional p diagnostic uses pulseIn().

const uint8_t PIN_TRIG = 42, PIN_ECHO = 43;
const uint8_t PWM_L = 6, DIR_L = 4, PWM_R = 7, DIR_R = 5;
const uint32_t CYCLE_MS = 65;
const uint32_t TRIGGER_US = 12;
const uint32_t MIN_ECHO_US = 100;        // shorter than the module's 2 cm minimum range
const uint32_t ECHO_TIMEOUT_US = 30000;  // ~5 m round trip; longer = no echo
const float US_PER_CM = 58.0f;

enum UsStatus : uint8_t { US_OK, US_WAITING, US_TIMEOUT, US_ERR_STUCK };
enum EchoResult : uint8_t {
  ECHO_COMPLETE, ECHO_NO_RISE, ECHO_NO_FALL, ECHO_IDLE_HIGH, ECHO_SHORT_PULSE, ECHO_RESULT_COUNT
};
const char* usName(UsStatus s) {
  switch (s) { case US_OK: return "US_OK"; case US_WAITING: return "US_WAITING";
               case US_TIMEOUT: return "US_TIMEOUT"; default: return "US_ERR_STUCK"; }
}

// ---------------- handler ----------------
volatile uint32_t pingUs = 0, echoRiseUs = 0, echoWidthUs = 0;
volatile bool echoArmed = false, echoDone = false, echoStarted = false, echoShortSeen = false;
void echoIsr() {
  if (!echoArmed) return;
  const uint32_t now = micros();
  if (now - pingUs >= ECHO_TIMEOUT_US) return;

  if (digitalRead(PIN_ECHO)) {
    if (!echoStarted) {
      echoRiseUs = now;
      echoStarted = true;
    }
  } else if (echoStarted) {
    const uint32_t width = now - echoRiseUs;
    if (width < MIN_ECHO_US) {
      echoShortSeen = true;
      echoStarted = false;
    } else {
      echoWidthUs = width;
      echoDone = true;
      echoArmed = false;
    }
  }
}

float calA = 1.0f, calB = 0.0f;   // calibrated cm = calA * raw + calB
UsStatus usStatus = US_WAITING;
float usCm = 0, usRawCm = 0;
uint32_t pingMs = 0, readings = 0;
bool waiting = false;
EchoResult lastEchoResult = ECHO_NO_RISE;

// Call every loop. Returns the latest status; a new reading is flagged by 'readings' increasing.
UsStatus usUpdate() {
  uint32_t nowUs = micros(), nowMs = millis();
  if (waiting) {
    const bool timedOut = nowUs - pingUs >= ECHO_TIMEOUT_US;
    noInterrupts();
    const bool done = echoDone, started = echoStarted, shortSeen = echoShortSeen;
    const uint32_t width = echoWidthUs;
    if (done || timedOut) echoArmed = false;
    interrupts();
    if (done) {
      waiting = false; readings++;
      usRawCm = width / US_PER_CM;
      usCm = calA * usRawCm + calB;
      usStatus = US_OK;
      lastEchoResult = ECHO_COMPLETE;
    } else if (timedOut) {
      waiting = false; readings++;
      if (started) lastEchoResult = ECHO_NO_FALL;
      else if (digitalRead(PIN_ECHO)) lastEchoResult = ECHO_IDLE_HIGH;
      else if (shortSeen) lastEchoResult = ECHO_SHORT_PULSE;
      else lastEchoResult = ECHO_NO_RISE;
      usStatus = lastEchoResult == ECHO_IDLE_HIGH ? US_ERR_STUCK : US_TIMEOUT;
    }
    return usStatus;
  }
  if (nowMs - pingMs >= CYCLE_MS) {
    pingMs = nowMs;
    if (digitalRead(PIN_ECHO)) {
      lastEchoResult = ECHO_IDLE_HIGH;
      usStatus = US_ERR_STUCK;
      ++readings;
      return usStatus;
    }
    digitalWrite(PIN_TRIG, HIGH);
    delayMicroseconds(TRIGGER_US);
    noInterrupts();
    echoDone = echoStarted = echoShortSeen = false;
    pingUs = micros();
    echoArmed = true;
    digitalWrite(PIN_TRIG, LOW);
    interrupts();
    waiting = true;
  }
  return usStatus;
}

// ---------------- tests ----------------
float refCm = 0, sumCm = 0, maxErr = 0, k1Ref = -1, k1Raw = 0;
int nMeas = 0, nTimeouts = 0; bool measuring = false, kCollect = false; int kWhich = 0; float kRef = 0, kSum = 0; int kN = 0;
int kPings = 0;
float kLow = 0, kHigh = 0;
bool stream = false, motorsOn = false;
uint32_t lastStreamMs = 0, lastLoopUs = 0, maxLoopUs = 0, loopCount = 0, statsStartMs = 0;
double loopSumUs = 0;
uint32_t lastReadings = 0;
bool pulseComparePending = false;
const uint8_t ECHO_CHECK_PINGS = 8;
uint8_t echoChecksRemaining = 0, echoCheckCounts[ECHO_RESULT_COUNT] = {};
float echoCheckLow = 0, echoCheckHigh = 0;

void setMotors(bool on) {
  digitalWrite(DIR_L, HIGH); digitalWrite(DIR_R, HIGH);
  analogWrite(PWM_L, on ? 90 : 0); analogWrite(PWM_R, on ? 90 : 0);
}

void help() { Serial.println(F("m <cm> measure | k1 <cm> / k2 <cm> calibrate | M motors | l loop stats | t stream | d echo check | p same-ping compare | ? help")); }

bool readyForPulseComparison() {
  return !motorsOn && !measuring && !kCollect && echoChecksRemaining == 0;
}

void printPulse(uint32_t width) {
  if (!width) {
    Serial.print(F("no complete pulse"));
    return;
  }
  Serial.print(width);
  Serial.print(F(" us ("));
  Serial.print(width / US_PER_CM, 2);
  Serial.print(F(" cm raw)"));
}

void comparePulseCapture() {
  usUpdate();  // Issue the normal trigger and arm the echo interrupt.
  if (!waiting) {
    Serial.println(F("Same-ping compare | ECHO high before trigger"));
    return;
  }
  // Keep interrupts enabled so both methods can observe the same rising and falling edges.
  const uint32_t pollingWidth = pulseIn(PIN_ECHO, HIGH, ECHO_TIMEOUT_US);
  // The polling method can return on a short pulse that the handler discards.
  // Collect the handler result within the original ping's timeout.
  while (waiting) usUpdate();
  const uint32_t interruptWidth = usStatus == US_OK ? echoWidthUs : 0;
  Serial.print(F("Same-ping compare | interrupt "));
  printPulse(interruptWidth);
  Serial.print(F(" | pulseIn "));
  printPulse(pollingWidth);
  Serial.println();
}

void collectEchoCheck() {
  if (lastEchoResult == ECHO_COMPLETE) {
    if (echoCheckCounts[ECHO_COMPLETE] == 0) echoCheckLow = echoCheckHigh = usRawCm;
    echoCheckLow = min(echoCheckLow, usRawCm);
    echoCheckHigh = max(echoCheckHigh, usRawCm);
  }
  ++echoCheckCounts[lastEchoResult];
  if (--echoChecksRemaining != 0) return;
  Serial.print(F("Echo check (8 pings) | complete "));
  Serial.print(echoCheckCounts[ECHO_COMPLETE]);
  Serial.print(F(" | no rise "));
  Serial.print(echoCheckCounts[ECHO_NO_RISE]);
  Serial.print(F(" | rise without fall "));
  Serial.print(echoCheckCounts[ECHO_NO_FALL]);
  Serial.print(F(" | idle high "));
  Serial.print(echoCheckCounts[ECHO_IDLE_HIGH]);
  Serial.print(F(" | short pulse only "));
  Serial.print(echoCheckCounts[ECHO_SHORT_PULSE]);
  if (echoCheckCounts[ECHO_COMPLETE]) {
    Serial.print(F(" | raw "));
    Serial.print(echoCheckLow, 2);
    Serial.print(F(" to "));
    Serial.print(echoCheckHigh, 2);
    Serial.print(F(" cm"));
  }
  Serial.println();
}

void collectCalibration(UsStatus sampleStatus) {
  ++kPings;
  if (sampleStatus == US_OK) {
    if (kN == 0) kLow = kHigh = usRawCm;
    kLow = min(kLow, usRawCm);
    kHigh = max(kHigh, usRawCm);
    kSum += usRawCm;
    ++kN;
  }

  if (kN < 20) {
    if (kPings >= 40) {
      kCollect = false;
      Serial.print(F("Calibration stopped: valid echoes "));
      Serial.print(kN);
      Serial.print('/');
      Serial.println(kPings);
    }
    return;
  }

  kCollect = false;
  const float raw = kSum / kN;
  Serial.print(F("calibration point ")); Serial.print(kWhich);
  Serial.print(F(": raw ")); Serial.print(raw, 2);
  Serial.print(F(" cm at ")); Serial.print(kRef, 1); Serial.println(F(" cm"));

  // Reject a calibration batch containing an echo far from its reference.
  const float setupTolerance = max(10.0f, 0.15f * kRef);
  if (kLow < kRef - setupTolerance || kHigh > kRef + setupTolerance) {
    Serial.print(F("Calibration rejected: raw range "));
    Serial.print(kLow, 2); Serial.print(F(" to ")); Serial.print(kHigh, 2);
    Serial.println(F(" cm. Check the target and run d before retrying."));
    return;
  }

  if (kWhich == 1) {
    k1Ref = kRef;
    k1Raw = raw;
  } else if (k1Ref > 0 && fabsf(raw - k1Raw) > 5 && (kRef - k1Ref) * (raw - k1Raw) > 0) {
    calA = (kRef - k1Ref) / (raw - k1Raw);
    calB = k1Ref - calA * k1Raw;
    Serial.print(F("calibration set: cm = "));
    Serial.print(calA, 4); Serial.print(F(" * raw + ")); Serial.println(calB, 3);
  } else {
    Serial.println(F("Use k1 and k2 at two well-separated distances."));
  }
}

void handleLine(String cmd) {
  cmd.trim(); if (!cmd.length()) return;
  if (cmd.startsWith("k1") || cmd.startsWith("k2")) {
    const float reference = cmd.substring(2).toFloat();
    if (!isfinite(reference) || reference <= 0) { Serial.println(F("usage: k1 <cm> or k2 <cm>")); return; }
    if (cmd[1] == '2' && (k1Ref <= 0 || reference == k1Ref)) {
      Serial.println(F("Capture k1 first, then put the target at a different distance for k2."));
      return;
    }
    kWhich = cmd[1] - '0'; kRef = reference;
    kCollect = true; kSum = 0; kN = 0; kPings = 0;
    return;
  }
  String arg = cmd.substring(1); arg.trim();
  switch (cmd[0]) {
    case 'm':
      refCm = arg.toFloat();
      if (refCm <= 0) { Serial.println(F("usage: m <cm>")); break; }
      measuring = true; sumCm = 0; maxErr = 0; nMeas = 0; nTimeouts = 0;
      break;
    case 'M': motorsOn = !motorsOn; setMotors(motorsOn); Serial.println(motorsOn ? F("motors ON (wheels off the table)") : F("motors off")); break;
    case 'l':
      Serial.print(F("loop period over ")); Serial.print((millis() - statsStartMs) / 1000); Serial.print(F(" s: max "));
      Serial.print(maxLoopUs / 1000.0f, 2); Serial.print(F(" ms, mean ")); Serial.print(loopSumUs / max(1UL, loopCount) / 1000.0, 3);
      Serial.println(maxLoopUs < 20000 ? F(" ms  PASS (< 20 ms)") : F(" ms  FAIL"));
      maxLoopUs = 0; loopSumUs = 0; loopCount = 0; statsStartMs = millis();
      break;
    case 't': stream = !stream; break;
    case 'd':
      stream = false;
      for (uint8_t &count : echoCheckCounts) count = 0;
      echoChecksRemaining = ECHO_CHECK_PINGS;
      break;
    case 'p':
      if (!readyForPulseComparison()) {
        Serial.println(F("Use p with the motors off and the other checks finished."));
        break;
      }
      stream = false;
      pulseComparePending = true;
      break;
    case '?': help(); break;
    default: Serial.println(F("unknown command, ? for help"));
  }
}

String line;
void setup() {
  pinMode(PIN_TRIG, OUTPUT); digitalWrite(PIN_TRIG, LOW);
  pinMode(PIN_ECHO, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_ECHO), echoIsr, CHANGE);
  pinMode(DIR_L, OUTPUT); pinMode(DIR_R, OUTPUT); setMotors(false);
  Serial.begin(115200);
  uint32_t t0 = millis(); while (!Serial && millis() - t0 < 2000) {}
  Serial.println(F("\nUT8 ultrasonic test (M3)"));
  Serial.println(F("TRIG D42 | ECHO D43"));
  help();
  statsStartMs = millis(); lastLoopUs = micros();
}

void loop() {
  uint32_t nowUs = micros();
  uint32_t period = nowUs - lastLoopUs; lastLoopUs = nowUs;
  maxLoopUs = max(maxLoopUs, period); loopSumUs += period; loopCount++;

  if (pulseComparePending && !waiting && millis() - pingMs >= CYCLE_MS) {
    pulseComparePending = false;
    if (readyForPulseComparison()) {
      comparePulseCapture();
      lastLoopUs = micros();
      return;
    }
  }

  UsStatus s = usUpdate();
  if (readings != lastReadings) {
    lastReadings = readings;
    if (echoChecksRemaining) collectEchoCheck();
    if (measuring) {
      if (s == US_OK) { sumCm += usCm; nMeas++; maxErr = max(maxErr, fabs(usCm - refCm)); }
      else nTimeouts++;
      if (nMeas >= 20 || nTimeouts >= 20) {
        measuring = false;
        float tol = refCm <= 60 ? 2.0f : 5.0f;
        Serial.print(F("at ")); Serial.print(refCm, 1); Serial.print(F(" cm: "));
        if (nMeas) {
          Serial.print(F("mean ")); Serial.print(sumCm / nMeas, 2);
          Serial.print(F(" cm, max error ")); Serial.print(maxErr, 2); Serial.print(F(" cm, "));
        } else {
          Serial.print(F("no valid echo, "));
        }
        Serial.print(nTimeouts);
        Serial.print(F(" timeouts (limit +-")); Serial.print(tol, 0);
        Serial.println(nMeas >= 20 && maxErr <= tol ? F(" cm)  PASS") : F(" cm)  FAIL"));
      }
    }
    if (kCollect) collectCalibration(s);
  }
  if (stream && millis() - lastStreamMs >= 200) {
    lastStreamMs = millis();
    Serial.print(usName(s));
    if (s == US_OK) { Serial.print(' '); Serial.print(usCm, 1); Serial.print(F(" cm")); }   // invalid readings never print a distance
    Serial.println();
  }
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { handleLine(line); line = ""; } else line += ch;
  }
}
