// U5 line follower handler test (SYSC 4805, Team Cerulean, M2)
// Board: Arduino Due. Non-blocking: no delay(), handler returns a status code (R16).
//
// Due wiring for this robot:
//   VCC -> Due 3.3V   (outputs MUST stay within 0-3.3 V; if the module only works
//                      at 5 V, its outputs need a level shifter before the Due)
//   GND -> Due GND
//   Right OUT1 -> D26, OUT2 -> D25, OUT3 -> D24.
//   Left OUT1 -> D29, OUT2 -> D28, OUT3 -> D27.
//   Each input is calibrated and checked for tape independently.
//
// At start the sensor must sit on plain FLOOR for 0.5 s. That reading is learned
// as "floor", so the sketch works whether the module outputs HIGH or LOW on tape.
//
// Serial (115200) commands:
//   r  show one raw reading for all six inputs
//   b  compare raw and debounced readings for two seconds with the target held still
//   c  re-run floor calibration
//   z  zero the detection counter
//   s  print summary
//   m  arm the built-in LED for video timing, with nothing connected to D13

const uint8_t PINS[] = {24, 25, 26, 27, 28, 29};
const uint8_t CHANNEL_COUNT = sizeof(PINS) / sizeof(PINS[0]);
const uint8_t FIRST_LEFT_CHANNEL = 3;

const uint32_t SAMPLE_US     = 1000;  // 1 kHz sampling
const uint8_t  DEBOUNCE_N    = 3;     // 3 equal samples = 3 ms (~0.75 mm at 25 cm/s)
const uint32_t CAL_MS        = 500;   // floor calibration window
const uint16_t CHATTER_LIMIT = 40;    // >40 raw edges on one channel in 100 ms = fault
const uint32_t BENCH_MS      = 2000;

enum LineStatus : uint8_t { LINE_CALIBRATING, LINE_CLEAR, LINE_TAPE, LINE_FAULT };
const char* statusName(LineStatus s) {
  switch (s) {
    case LINE_CALIBRATING: return "CALIBRATING";
    case LINE_CLEAR:       return "CLEAR";
    case LINE_TAPE:        return "TAPE";
    default:               return "FAULT";
  }
}

// handler state
uint8_t  floorLevel[CHANNEL_COUNT];
uint8_t  onTape[CHANNEL_COUNT];          // 0 or 1, debounced per channel
uint8_t  sameCount[CHANNEL_COUNT];
uint8_t  raw[CHANNEL_COUNT];
uint8_t  lastRaw[CHANNEL_COUNT];
uint16_t edges[CHANNEL_COUNT];
uint32_t calStart, calHigh[CHANNEL_COUNT], calTotal;
uint32_t lastSampleUs, chatterWindowMs;
LineStatus status = LINE_CALIBRATING;
uint8_t faultChannel = 255;
bool floorCalibrated = false;

// test bookkeeping
uint32_t detections = 0, tapeSinceMs = 0;
bool videoMarkerEnabled = false;

struct BenchChannel {
  uint32_t tapeSamples;
  uint32_t streak;
  uint32_t longestStreak;
  uint32_t rawChangedSamples;
  uint32_t rawStreak;
  uint32_t longestRawStreak;
};

BenchChannel bench[CHANNEL_COUNT];
bool benchRunning = false;
uint32_t benchStartMs, benchSamples;

void printGroupedLevels(const uint8_t *levels) {
  Serial.print(F("RIGHT D24 D25 D26 ="));
  for (uint8_t i = 0; i < CHANNEL_COUNT; ++i) {
    if (i == FIRST_LEFT_CHANNEL) Serial.print(F(" | LEFT D27 D28 D29 ="));
    Serial.print(' ');
    Serial.print(levels[i]);
  }
}

void startCalibration() {
  if (benchRunning) Serial.println(F("Bench check canceled for calibration."));
  benchRunning = false;
  status = LINE_CALIBRATING;
  floorCalibrated = false;
  calStart = millis();
  calTotal = 0;
  for (uint8_t i = 0; i < CHANNEL_COUNT; ++i) {
    calHigh[i] = 0;
    onTape[i] = false;
    sameCount[i] = 0;
    edges[i] = 0;
  }
  faultChannel = 255;
  Serial.println(F("Calibrating: keep sensor on plain floor..."));
}

// Call every loop. Returns current status; does nothing until the next sample time.
LineStatus lineUpdate() {
  uint32_t nowUs = micros();
  if ((uint32_t)(nowUs - lastSampleUs) < SAMPLE_US) return status;
  lastSampleUs = nowUs;

  for (uint8_t i = 0; i < CHANNEL_COUNT; ++i) raw[i] = digitalRead(PINS[i]);

  if (status == LINE_CALIBRATING) {
    for (uint8_t i = 0; i < CHANNEL_COUNT; ++i) calHigh[i] += raw[i];
    calTotal++;
    if (millis() - calStart >= CAL_MS) {
      bool stable = true;
      for (uint8_t i = 0; i < CHANNEL_COUNT; ++i) {
        // floor level must be consistent for >=95% of samples
        uint32_t hi = calHigh[i], lo = calTotal - hi;
        floorLevel[i] = (hi > lo) ? HIGH : LOW;
        if ((hi > lo ? hi : lo) * 100 < calTotal * 95) { stable = false; faultChannel = i; }
        lastRaw[i] = raw[i];
      }
      floorCalibrated = stable;
      status = stable ? LINE_CLEAR : LINE_FAULT;
      chatterWindowMs = millis();
      Serial.print(F("Floor levels | "));
      printGroupedLevels(floorLevel);
      Serial.println(stable ? F(" -> OK") : F(" -> UNSTABLE, check sensor/height"));
    }
    return status;
  }
  if (status == LINE_FAULT) return status;   // latched until 'c'

  bool any = false;
  for (uint8_t i = 0; i < CHANNEL_COUNT; ++i) {
    if (raw[i] != lastRaw[i]) { edges[i]++; sameCount[i] = 1; lastRaw[i] = raw[i]; }
    else if (sameCount[i] < 255) sameCount[i]++;
    if (sameCount[i] >= DEBOUNCE_N) onTape[i] = (raw[i] != floorLevel[i]);
    any |= onTape[i];
  }

  if (millis() - chatterWindowMs >= 100) {
    for (uint8_t i = 0; i < CHANNEL_COUNT; ++i) {
      if (edges[i] > CHATTER_LIMIT) { status = LINE_FAULT; faultChannel = i; }
      edges[i] = 0;
    }
    chatterWindowMs = millis();
    if (status == LINE_FAULT) return status;
  }

  status = any ? LINE_TAPE : LINE_CLEAR;
  return status;
}

void startBenchCheck() {
  if (benchRunning) return;
  if (!floorCalibrated) {
    Serial.println(F("Calibrate on plain floor with c before running b."));
    return;
  }

  for (BenchChannel &channel : bench) channel = BenchChannel{};
  benchSamples = 0;
  Serial.println(F("Raw + debounced bench check running for 2 s. Hold the target still."));
  benchStartMs = millis();
  benchRunning = true;
}

void updateBenchCheck() {
  ++benchSamples;
  for (uint8_t i = 0; i < CHANNEL_COUNT; ++i) {
    BenchChannel &channel = bench[i];
    if (raw[i] != floorLevel[i]) {
      ++channel.rawChangedSamples;
      ++channel.rawStreak;
      if (channel.rawStreak > channel.longestRawStreak) channel.longestRawStreak = channel.rawStreak;
    } else {
      channel.rawStreak = 0;
    }
    if (status != LINE_FAULT && onTape[i]) {
      ++channel.tapeSamples;
      ++channel.streak;
      if (channel.streak > channel.longestStreak) channel.longestStreak = channel.streak;
    } else {
      channel.streak = 0;
    }
  }

  if (millis() - benchStartMs < BENCH_MS) return;
  benchRunning = false;

  Serial.println(F("UT5 bench result | 2 s | about 1 ms per sample"));
  if (status == LINE_FAULT) Serial.println(F("Input fault. Raw results are available. Send c on plain floor to clear the fault."));
  for (uint8_t i = 0; i < CHANNEL_COUNT; ++i) {
    const BenchChannel &channel = bench[i];
    Serial.print(i < FIRST_LEFT_CHANNEL ? F("RIGHT D") : F("LEFT D"));
    Serial.print(PINS[i]);
    Serial.print(F(" | "));
    if (status == LINE_FAULT) {
      Serial.print(F("FAULT"));
    } else {
      if (channel.tapeSamples == 0) Serial.print(F("CLEAR"));
      else if (channel.tapeSamples == benchSamples) Serial.print(F("STEADY TAPE"));
      else Serial.print(F("INTERMITTENT"));
      Serial.print(F(" | tape samples "));
      Serial.print(channel.tapeSamples);
      Serial.print('/');
      Serial.print(benchSamples);
      Serial.print(F(" | longest stretch "));
      Serial.print(channel.longestStreak);
      Serial.print(F(" samples"));
    }
    Serial.print(F(" | floor "));
    Serial.print(floorLevel[i]);
    Serial.print(F(" | raw changed "));
    Serial.print(channel.rawChangedSamples);
    Serial.print('/');
    Serial.print(benchSamples);
    Serial.print(F(" | longest raw stretch "));
    Serial.print(channel.longestRawStreak);
    Serial.println(F(" samples"));
  }
}

void setup() {
  Serial.begin(115200);
  for (uint8_t pin : PINS) pinMode(pin, INPUT);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 2000) {}  // setup only, not the control loop
  Serial.println(F("\nUT5 line follower | RIGHT D24-D26 | LEFT D27-D29"));
  Serial.println(F("Tape detection checks all six inputs."));
  Serial.println(F("Left wiring: OUT1=D29, OUT2=D28, OUT3=D27."));
  Serial.println(F("Commands: r raw, b 2 s raw + debounced bench, c calibrate, z zero, s summary, m video marker (D13 free)"));
  startCalibration();
}

void loop() {
  static LineStatus prev = LINE_CALIBRATING;
  static uint8_t lastTapeMask = 0;
  const uint32_t sampleBefore = lastSampleUs;
  LineStatus s = lineUpdate();

  uint8_t tapeMask = 0;
  for (uint8_t i = 0; i < CHANNEL_COUNT; ++i) tapeMask |= onTape[i] << i;
  const bool statusChanged = s != prev;
  const bool channelsChanged = s == LINE_TAPE && tapeMask != lastTapeMask;
  const uint32_t now = millis();
  const uint32_t tapeDurationMs = now - tapeSinceMs;
  if (statusChanged && s == LINE_TAPE) {
    if (videoMarkerEnabled) digitalWrite(LED_BUILTIN, HIGH);
    detections++;
    tapeSinceMs = now;
  }
  if ((statusChanged || channelsChanged) && !benchRunning) {
    Serial.print(now); Serial.print(F(" ms  "));
    if (statusChanged) {
      Serial.print(statusName(prev)); Serial.print(F(" -> ")); Serial.print(statusName(s));
    } else {
      Serial.print(F("TAPE inputs changed"));
    }
    Serial.print(F("  [tape "));
    printGroupedLevels(onTape);
    Serial.print(']');
    if (statusChanged && prev == LINE_TAPE) { Serial.print(F("  on tape ")); Serial.print(tapeDurationMs); Serial.print(F(" ms")); }
    if (statusChanged && s == LINE_TAPE) { Serial.print(F("  #")); Serial.print(detections); }
    if (s == LINE_FAULT && faultChannel < CHANNEL_COUNT) {
      Serial.print(F("  channel D"));
      Serial.print(PINS[faultChannel]);
    }
    Serial.println();
  }
  prev = s;
  lastTapeMask = tapeMask;

  if (benchRunning && lastSampleUs != sampleBefore) updateBenchCheck();

  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'r') {
      uint8_t snapshot[CHANNEL_COUNT];
      for (uint8_t i = 0; i < CHANNEL_COUNT; ++i) snapshot[i] = digitalRead(PINS[i]);
      Serial.print(F("raw "));
      printGroupedLevels(snapshot);
      Serial.println();
    } else if (c == 'b') startBenchCheck();
    else if (c == 'c') { startCalibration(); prev = LINE_CALIBRATING; }
    else if (c == 'z') {
      detections = 0;
      if (videoMarkerEnabled) digitalWrite(LED_BUILTIN, LOW);
      Serial.println(F("Counter zeroed"));
    } else if (c == 'm') {
      if (s != LINE_CLEAR) {
        Serial.println(F("Start on plain floor and wait for CLEAR before arming the video marker."));
      } else {
        pinMode(LED_BUILTIN, OUTPUT);
        digitalWrite(LED_BUILTIN, LOW);
        videoMarkerEnabled = true;
        Serial.println(F("D13 LED armed. It stays on after detection until you send z."));
      }
    }
    else if (c == 's') {
      Serial.print(F("Status ")); Serial.print(statusName(s));
      Serial.print(F(", detections ")); Serial.println(detections);
    }
  }
}
