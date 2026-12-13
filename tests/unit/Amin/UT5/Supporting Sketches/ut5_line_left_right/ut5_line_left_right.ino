// Team Cerulean UT5 diagnostic. Arduino Due programming port, 115200 baud.
// These are the Due pin groups reported for this robot.
// Keep the robot stationary with sensor power on. This sketch only reads the six pins.

const uint8_t sensorPins[] = {24, 25, 26, 27, 28, 29};
const uint8_t pinCount = sizeof(sensorPins) / sizeof(sensorPins[0]);
const uint8_t pinsPerSide = 3;
const uint8_t snapshotSamples = 16;
const uint8_t surfaceSamples = 64;
const uint8_t allowedUnstableSamples = 3;
const uint32_t diagnosticMs = 15000;

uint8_t surfaceHighCounts[3][pinCount] = {};
uint8_t nextSurface = 0;

uint8_t readPins() {
  uint8_t levels = 0;
  for (uint8_t i = 0; i < pinCount; ++i) {
    if (digitalRead(sensorPins[i]) == HIGH) levels |= 1U << i;
  }
  return levels;
}

void countHighSamples(uint8_t *highCounts, uint8_t samples) {
  for (uint8_t i = 0; i < pinCount; ++i) highCounts[i] = 0;
  for (uint8_t sample = 0; sample < samples; ++sample) {
    const uint8_t levels = readPins();
    for (uint8_t i = 0; i < pinCount; ++i) {
      highCounts[i] += (levels >> i) & 1U;
    }
    delay(5);
  }
}

char levelLabel(uint8_t highCount, uint8_t samples, uint8_t tolerance) {
  if (highCount <= tolerance) return '0';
  if (highCount >= samples - tolerance) return '1';
  return '?';
}

void printSnapshot() {
  uint8_t highCounts[pinCount];
  countHighSamples(highCounts, snapshotSamples);
  Serial.print(F("RIGHT"));
  for (uint8_t i = 0; i < pinCount; ++i) {
    if (i == pinsPerSide) Serial.print(F(" | LEFT"));
    Serial.print(F("  D"));
    Serial.print(sensorPins[i]);
    Serial.print('=');
    Serial.print(levelLabel(highCounts[i], snapshotSamples, 0));
  }
  Serial.println();
}

void printSurfaceResults() {
  Serial.println(F("Contrast check | white / black / white"));
  bool found = false;
  for (uint8_t i = 0; i < pinCount; ++i) {
    const char white1 = levelLabel(surfaceHighCounts[0][i], surfaceSamples, allowedUnstableSamples);
    const char black = levelLabel(surfaceHighCounts[1][i], surfaceSamples, allowedUnstableSamples);
    const char white2 = levelLabel(surfaceHighCounts[2][i], surfaceSamples, allowedUnstableSamples);
    Serial.print('D');
    Serial.print(sensorPins[i]);
    Serial.print(F("  "));
    Serial.print(white1);
    Serial.print(F(" / "));
    Serial.print(black);
    Serial.print(F(" / "));
    Serial.print(white2);
    if (white1 != '?' && black != '?' && white1 == white2 && white1 != black) {
      Serial.print(F("  REPEATABLE | black="));
      Serial.print(black);
      found = true;
    }
    Serial.println();
  }
  if (!found) Serial.println(F("No repeatable digital response in this check."));
}

void captureSurface(int command) {
  const int expected = nextSurface == 1 ? 'b' : 'w';
  if (command != expected) {
    Serial.println(expected == 'b' ? F("Slide to the black stripe and send b.")
                                  : F("Put white paper under the sensor and send w."));
    return;
  }

  countHighSamples(surfaceHighCounts[nextSurface], surfaceSamples);
  ++nextSurface;
  if (nextSurface == 1) {
    Serial.println(F("White saved. Slide to the black stripe and send b."));
  } else if (nextSurface == 2) {
    Serial.println(F("Black saved. Slide back to white and send w."));
  } else {
    printSurfaceResults();
    nextSurface = 0;
  }
}

void runDiagnostic() {
  Serial.println(F("Watching all six pins for 15 s. Keep everything still."));
  uint32_t highCounts[pinCount] = {};
  uint32_t changes[pinCount] = {};
  uint32_t samples = 0;
  uint32_t allLowSamples = 0;
  uint32_t allLowRuns = 0;
  uint32_t longestAllLow = 0;
  uint32_t currentAllLow = 0;
  const uint8_t initial = readPins();
  uint8_t previous = initial;
  const uint32_t start = millis();

  do {
    const uint8_t levels = readPins();
    const uint8_t changed = levels ^ previous;
    for (uint8_t i = 0; i < pinCount; ++i) {
      highCounts[i] += (levels >> i) & 1U;
      changes[i] += (changed >> i) & 1U;
    }
    if (levels == 0) {
      if (currentAllLow == 0) ++allLowRuns;
      ++allLowSamples;
      ++currentAllLow;
      if (currentAllLow > longestAllLow) longestAllLow = currentAllLow;
    } else {
      currentAllLow = 0;
    }
    previous = levels;
    ++samples;
    delayMicroseconds(1000);
  } while (millis() - start < diagnosticMs);

  Serial.print(F("UT5 stationary diagnostic | samples="));
  Serial.println(samples);
  for (uint8_t i = 0; i < pinCount; ++i) {
    Serial.print('D');
    Serial.print(sensorPins[i]);
    Serial.print(F(" "));
    Serial.print((initial >> i) & 1U);
    Serial.print(F(" -> "));
    Serial.print((previous >> i) & 1U);
    Serial.print(F(" | changes="));
    Serial.print(changes[i]);
    Serial.print(F(" | HIGH samples="));
    Serial.println(highCounts[i]);
  }
  Serial.print(F("All six LOW | samples="));
  Serial.print(allLowSamples);
  Serial.print(F(" | runs="));
  Serial.print(allLowRuns);
  Serial.print(F(" | longest run in samples="));
  Serial.println(longestAllLow);
}

void setup() {
  for (uint8_t pin : sensorPins) pinMode(pin, INPUT);
  Serial.begin(115200);
  Serial.println(F("UT5 left/right pin check. r = one reading, d = 15 s stationary diagnostic."));
  Serial.println(F("Contrast check: send w on white, b on black, then w on white again."));
}

void loop() {
  const int command = Serial.read();
  if (command == 'r') printSnapshot();
  if (command == 'd') runDiagnostic();
  if (command == 'w' || command == 'b') captureSurface(command);
}
