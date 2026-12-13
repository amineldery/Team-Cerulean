// Arduino Due Programming Port, Serial Monitor at 115200 baud.
// Keep the Cytron switch off. Power the Due over USB before applying the
// BabyBuck input supply, and switch the supply off before moving the probe.
//
// BabyBuck VIN or VOUT -- 100k ohm --+-- A3 on Due
//                                    |
//                                  10k ohm
//                                    |
// BabyBuck GND ----------------------+-- GND on Due
// Use 5% or better resistors. Test one point at a time, up to 32 V DC.
// Never connect VIN or VOUT directly to A3.

constexpr int kSensePin = A3;
constexpr int kMotorPins[] = {4, 5, 6, 7};
constexpr int kSampleCount = 16;
constexpr float kAdcReference = 3.3f;
constexpr int kAdcMax = 4095;
constexpr float kDividerRatio = (100000.0f + 10000.0f) / 10000.0f;

void setup() {
  for (int pin : kMotorPins) {
    digitalWrite(pin, LOW);
    pinMode(pin, OUTPUT);
  }

  pinMode(kSensePin, INPUT);
  analogReadResolution(12);
  Serial.begin(115200);
  Serial.println("BabyBuck power check | A3 via 100k/10k divider");
  Serial.println("Read VIN first, then VOUT. Power off before moving the test lead.");
}

void loop() {
  analogRead(kSensePin);
  uint32_t total = 0;
  for (int sample = 0; sample < kSampleCount; ++sample) {
    total += analogRead(kSensePin);
    delay(2);
  }

  const float adcCounts = total / static_cast<float>(kSampleCount);
  const float testPointVolts = adcCounts * kAdcReference * kDividerRatio / kAdcMax;

  if (adcCounts >= kAdcMax - 5) {
    Serial.println("ADC near full scale. Switch off and check the divider wiring.");
  } else {
    Serial.print("Test point: ");
    Serial.print(testPointVolts, 2);
    Serial.println(" V");
  }
  delay(500);
}
