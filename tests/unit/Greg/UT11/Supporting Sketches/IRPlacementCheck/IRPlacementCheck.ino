#include <Arduino.h>

const uint8_t leftIrPin = 42;
const uint8_t rightIrPin = 44;

void setup();
void loop();

void setup() {
  for (uint8_t pin = 4; pin <= 7; ++pin) {
    digitalWrite(pin, LOW);
    pinMode(pin, OUTPUT);
  }

  pinMode(leftIrPin, INPUT);
  pinMode(rightIrPin, INPUT);
  Serial.begin(115200);
}

void loop() {
  static int previousLeft = -1;
  static int previousRight = -1;
  static uint32_t lastPrint = 0;

  int left = digitalRead(leftIrPin);
  int right = digitalRead(rightIrPin);
  uint32_t now = millis();

  if (left != previousLeft || right != previousRight || now - lastPrint >= 1000) {
    Serial.print(left == LOW ? F("Left: BOX") : F("Left: clear"));
    Serial.println(right == LOW ? F(" | Right: BOX") : F(" | Right: clear"));
    previousLeft = left;
    previousRight = right;
    lastPrint = now;
  }
  delay(20);
}
