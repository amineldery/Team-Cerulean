const int sharpPin = A1;  // Use A2 if the sensor is wired to A2.

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);
}

void loop() {
  const int samples = 8;
  long total = 0;
  for (int i = 0; i < samples; ++i) {
    total += analogRead(sharpPin);
    delay(4);
  }

  const float voltage = (total / float(samples)) * 3.3f / 4095.0f;
  Serial.print("Sharp: ");
  Serial.print(voltage, 3);
  Serial.println(" V");
  delay(250);
}
