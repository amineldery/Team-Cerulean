// Team Cerulean UT5 diagnostic for the Arduino Due programming port.
// Read-only. Keep the robot stationary and take three snapshots using
// white paper close to one downward-facing sensor, air, then white again.
// D0-D1 and D14-D21 are left alone (serial and I2C).

const uint8_t digitalPins[] = {
  2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13,
  22, 23, 24, 25, 26, 27, 28, 29, 30, 31, 32, 33, 34, 35, 36, 37,
  38, 39, 40, 41, 42, 43, 44, 45, 46, 47, 48, 49, 50, 51, 52, 53
};
const uint8_t analogPins[] = {A0, A1, A2, A3, A4, A5, A6, A7, A8, A9, A10, A11};
const uint8_t digitalCount = sizeof(digitalPins) / sizeof(digitalPins[0]);
const uint8_t analogCount = sizeof(analogPins) / sizeof(analogPins[0]);
const uint8_t sampleCount = 16;
const float voltsPerCount = 3.3f / 4095.0f;

struct Snapshot {
  uint8_t highCount[digitalCount];
  float analogVolts[analogCount];
};

Snapshot captures[3];
uint8_t nextCapture = 0;

int stableLevel(uint8_t highCount) {
  if (highCount <= 1) return LOW;
  if (highCount >= sampleCount - 1) return HIGH;
  return -1;
}

void takeSnapshot(Snapshot &snapshot) {
  snapshot = Snapshot{};
  uint32_t totals[analogCount] = {};
  for (uint8_t sample = 0; sample < sampleCount; ++sample) {
    for (uint8_t i = 0; i < digitalCount; ++i) {
      snapshot.highCount[i] += digitalRead(digitalPins[i]) == HIGH;
    }
    for (uint8_t i = 0; i < analogCount; ++i) {
      analogRead(analogPins[i]);  // Discard the first conversion after switching channels.
      totals[i] += analogRead(analogPins[i]);
    }
    delay(10);
  }
  for (uint8_t i = 0; i < analogCount; ++i) {
    snapshot.analogVolts[i] = totals[i] * voltsPerCount / sampleCount;
  }
}

void printResults() {
  bool found = false;
  Serial.println(F("Results (white / air / white):"));
  for (uint8_t i = 0; i < digitalCount; ++i) {
    const uint8_t pin = digitalPins[i];
    const int first = stableLevel(captures[0].highCount[i]);
    const int air = stableLevel(captures[1].highCount[i]);
    const int last = stableLevel(captures[2].highCount[i]);
    const bool candidate = first >= 0 && air >= 0 && first != air && first == last;
    if (candidate || pin == 30 || pin == 32 || pin == 34) {
      Serial.print('D');
      Serial.print(pin);
      Serial.print(F(" | HIGH samples out of 16: "));
      Serial.print(captures[0].highCount[i]);
      Serial.print(F(" / "));
      Serial.print(captures[1].highCount[i]);
      Serial.print(F(" / "));
      Serial.print(captures[2].highCount[i]);
      Serial.println(candidate ? F("  CANDIDATE") : F("  no repeatable flip"));
    }
    found |= candidate;
  }

  for (uint8_t i = 0; i < analogCount; ++i) {
    const float first = captures[0].analogVolts[i];
    const float air = captures[1].analogVolts[i];
    const float last = captures[2].analogVolts[i];
    const float firstChange = first - air;
    const float lastChange = last - air;
    const bool sameDirection = firstChange * lastChange > 0.0f;
    if (sameDirection && fabsf(firstChange) >= 0.12f && fabsf(lastChange) >= 0.12f
        && fabsf(first - last) <= 0.10f) {
      Serial.print('A');
      Serial.print(i);
      Serial.print(F(" | volts: "));
      Serial.print(first, 3);
      Serial.print(F(" / "));
      Serial.print(air, 3);
      Serial.print(F(" / "));
      Serial.print(last, 3);
      Serial.println(F("  CANDIDATE"));
      found = true;
    }
  }
  if (!found) Serial.println(F("No repeatable candidate on the scanned pins."));
}

void setup() {
  for (uint8_t pin : digitalPins) pinMode(pin, INPUT);
  analogReadResolution(12);
  Serial.begin(115200);
  Serial.println(F("UT5 line sensor pin finder"));
  Serial.println(F("Hold white paper close under ONE sensor and send 1."));
}

void loop() {
  if (!Serial.available()) return;
  const int command = Serial.read();
  if (command == '1') nextCapture = 0;
  if (command != '1' + nextCapture) return;

  takeSnapshot(captures[nextCapture]);
  ++nextCapture;
  if (nextCapture == 1) {
    Serial.println(F("White saved. Pull the paper away, then send 2."));
  } else if (nextCapture == 2) {
    Serial.println(F("Air saved. Put the paper back at the same spot, then send 3."));
  } else {
    printResults();
    nextCapture = 0;
    Serial.println(F("Send 1 to start another check."));
  }
}
