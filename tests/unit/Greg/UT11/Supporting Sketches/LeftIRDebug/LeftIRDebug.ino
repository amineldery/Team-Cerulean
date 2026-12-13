#include <Arduino.h>

const uint8_t leftIrPin = 51;

void setup();
void loop();

void setup() {
  for (uint8_t pin = 4; pin <= 7; ++pin) {
    digitalWrite(pin, LOW);
    pinMode(pin, OUTPUT);
  }

  pinMode(leftIrPin, INPUT);
  Serial.begin(115200);
}

void loop() {
  unsigned int lowSamples = 0;
  const unsigned int sampleCount = 50;

  for (unsigned int sample = 0; sample < sampleCount; ++sample) {
    if (digitalRead(leftIrPin) == LOW) {
      ++lowSamples;
    }
    delay(10);
  }

  Serial.print(F("D51 LOW samples: "));
  Serial.print(lowSamples);
  Serial.print('/');
  Serial.println(sampleCount);
}
