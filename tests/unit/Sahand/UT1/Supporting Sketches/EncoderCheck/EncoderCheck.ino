// Arduino Due. Left encoder D2, right encoder D3.
constexpr uint8_t encoderPins[] = {2, 3};
constexpr uint8_t motorPins[] = {4, 5, 6, 7};
volatile uint32_t edges[2] = {};
volatile uint32_t lastEdgeUs[2] = {};

void countEdge(uint8_t side) {
  const uint32_t now = micros();
  if (now - lastEdgeUs[side] >= 10000) {
    lastEdgeUs[side] = now;
    ++edges[side];
  }
}

void leftEdge() { countEdge(0); }
void rightEdge() { countEdge(1); }

void setup() {
  for (uint8_t pin : motorPins) {
    digitalWrite(pin, LOW);
    pinMode(pin, OUTPUT);
  }
  for (uint8_t pin : encoderPins) {
    pinMode(pin, INPUT_PULLUP);
  }
  attachInterrupt(digitalPinToInterrupt(encoderPins[0]), leftEdge, CHANGE);
  attachInterrupt(digitalPinToInterrupt(encoderPins[1]), rightEdge, CHANGE);
  Serial.begin(115200);
  Serial.println("Encoder check: z = zero, e = show counts");
}

void loop() {
  if (!Serial.available()) return;

  const char command = Serial.read();
  if (command == 'z') {
    noInterrupts();
    edges[0] = 0;
    edges[1] = 0;
    interrupts();
    Serial.println("Counts zeroed");
  } else if (command == 'e') {
    noInterrupts();
    const uint32_t left = edges[0];
    const uint32_t right = edges[1];
    interrupts();
    Serial.print("Since z: left ");
    Serial.print(left);
    Serial.print(" | right ");
    Serial.println(right);
  }
}
