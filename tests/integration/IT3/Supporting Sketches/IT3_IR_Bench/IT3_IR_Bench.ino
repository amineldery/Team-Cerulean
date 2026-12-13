#include <Arduino.h>

// IT3 motor-off IR bench check. Match the current integrated sketch.
constexpr uint8_t IR_PINS[] = {51, 44};
constexpr uint16_t SAMPLES = 200;
volatile uint32_t fallingEdges[2]{};

void leftFalling() { ++fallingEdges[0]; }
void rightFalling() { ++fallingEdges[1]; }

void setup() {
  // D6/D7 are the Cytron speed inputs. Hold both LOW throughout this test.
  for (uint8_t pin = 4; pin <= 7; ++pin) {
    digitalWrite(pin, LOW);
    pinMode(pin, OUTPUT);
  }
  for (const uint8_t pin : IR_PINS) pinMode(pin, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(IR_PINS[0]), leftFalling, FALLING);
  attachInterrupt(digitalPinToInterrupt(IR_PINS[1]), rightFalling, FALLING);
  Serial.begin(115200);
  Serial.println("IT3 IR bench | motors off | left D51, right D44 | LOW means detected");
  Serial.println("c path clear | l box at 8 cm left | r box at 8 cm right | 2 s capture");
}

void loop() {
  if (!Serial.available()) return;
  const int command = Serial.read();
  if (command != 'c' && command != 'l' && command != 'r') return;

  uint16_t low[2]{};
  noInterrupts();
  fallingEdges[0] = fallingEdges[1] = 0;
  interrupts();
  for (uint16_t sample = 0; sample < SAMPLES; ++sample) {
    for (uint8_t side = 0; side < 2; ++side) {
      low[side] += digitalRead(IR_PINS[side]) == LOW;
    }
    delay(10);
  }
  noInterrupts();
  const uint32_t leftEdges = fallingEdges[0], rightEdges = fallingEdges[1];
  interrupts();

  Serial.print(command == 'c' ? "Clear path" : command == 'l' ? "Box at left" : "Box at right");
  Serial.print(" | left D51 LOW ");
  Serial.print(low[0]);
  Serial.print("/200, falling edges ");
  Serial.print(leftEdges);
  Serial.print(" | right D44 LOW ");
  Serial.print(low[1]);
  Serial.print("/200, falling edges ");
  Serial.println(rightEdges);
}
