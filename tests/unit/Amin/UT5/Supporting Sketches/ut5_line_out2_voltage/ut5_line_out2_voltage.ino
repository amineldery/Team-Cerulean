#include <Arduino.h>

// Temporarily move left OUT1 from D29 to an unused A4. The signal must
// be within 0-3.3 V and share the Due ground. Restore the wire after testing.

constexpr uint8_t SENSOR_INPUT = A4;
constexpr uint16_t SAMPLE_COUNT = 128;
constexpr float VOLTS_PER_COUNT = 3.3f / 4095.0f;

struct Reading {
  uint16_t low, high;
  float average;
};

Reading floorReading;
bool floorCaptured = false;

Reading sampleInput() {
  uint16_t low = 4095, high = 0;
  uint32_t total = 0;
  analogRead(SENSOR_INPUT);
  for (uint16_t sample = 0; sample < SAMPLE_COUNT; ++sample) {
    const uint16_t counts = analogRead(SENSOR_INPUT);
    if (counts < low) low = counts;
    if (counts > high) high = counts;
    total += counts;
    delay(2);
  }
  return {low, high, total / float(SAMPLE_COUNT)};
}

void printReading(const char *surface, const Reading &reading) {
  Serial.print(surface);
  Serial.print(F(" | A4 average "));
  Serial.print(reading.average * VOLTS_PER_COUNT, 3);
  Serial.print(F(" V | range "));
  Serial.print(reading.low * VOLTS_PER_COUNT, 3);
  Serial.print(F(" to "));
  Serial.print(reading.high * VOLTS_PER_COUNT, 3);
  Serial.println(F(" V"));
}

void setup() {
  analogReadResolution(12);
  Serial.begin(115200);
  Serial.println(F("UT5 analog contrast check | left OUT1 on A4"));
  Serial.println(F("Send f with bare floor underneath, then t with tape at the same height."));
}

void loop() {
  const int command = Serial.read();
  if (command == 'f') {
    floorReading = sampleInput();
    floorCaptured = true;
    printReading("FLOOR", floorReading);
  } else if (command == 't') {
    if (!floorCaptured) {
      Serial.println(F("Capture bare floor with f first."));
      return;
    }
    const Reading tape = sampleInput();
    printReading("TAPE", tape);
    Serial.print(F("Tape minus floor average: "));
    Serial.print((tape.average - floorReading.average) * VOLTS_PER_COUNT, 3);
    Serial.println(F(" V"));
    if (floorReading.high < tape.low || tape.high < floorReading.low) {
      Serial.println(F("The sampled voltage ranges are separate."));
    } else {
      Serial.println(F("The sampled voltage ranges overlap."));
    }
  }
}
