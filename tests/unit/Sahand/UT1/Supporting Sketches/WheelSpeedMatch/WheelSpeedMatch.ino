#include <Arduino.h>

// a = backward, b = forward, x = stop. Serial Monitor: 115200 baud.
// These are the repo pins. Use 22 and 23 here if that is your actual wiring.
const uint8_t encoderPins[] = {2, 3};
const uint8_t directionPins[] = {4, 5};
const uint8_t enablePins[] = {6, 7};

// Starting values for the kit. Enter your measured values for accurate cm/s.
const float wheelDiameterCm[] = {6.5f, 6.5f};
const uint16_t fallingEdgesPerTurn[] = {10, 10};
const float targetCmPerSec = 20.0f;
const uint32_t runMs = 3000;
const uint32_t pwmPeriodUs = 10000;
const uint32_t encoderTimeoutUs = 900000;

volatile uint32_t lastEdgeUs[2] = {};
volatile uint32_t edgePeriodUs[2] = {};
float duty[2] = {};
float integral[2] = {};
bool running = false;
uint32_t startedMs = 0, stoppedMs = 0, updatedMs = 0, reportedMs = 0;
uint32_t pwmStartUs = 0;

void recordEdge(uint8_t side);
void countLeft();
void countRight();
void stopMotors(const char* message);
void startMotors(bool forward);
void setup();
void loop();

void recordEdge(uint8_t side) {
  uint32_t now = micros();
  uint32_t previous = lastEdgeUs[side];
  if (previous == 0 || now - previous >= 2000) {
    edgePeriodUs[side] = previous == 0 ? 0 : now - previous;
    lastEdgeUs[side] = now;
  }
}

void countLeft() { recordEdge(0); }
void countRight() { recordEdge(1); }

void stopMotors(const char* message) {
  for (uint8_t pin : enablePins) {
    digitalWrite(pin, LOW);
  }
  running = false;
  stoppedMs = millis();
  Serial.println(message);
}

void startMotors(bool forward) {
  for (uint8_t side = 0; side < 2; ++side) {
    digitalWrite(directionPins[side], forward ? HIGH : LOW);
    duty[side] = 0;
    integral[side] = 0;
  }
  noInterrupts();
  lastEdgeUs[0] = lastEdgeUs[1] = 0;
  edgePeriodUs[0] = edgePeriodUs[1] = 0;
  interrupts();
  startedMs = updatedMs = reportedMs = millis();
  pwmStartUs = micros();
  running = true;
}

void setup() {
  for (int pin = 4; pin <= 7; ++pin) {
    digitalWrite(pin, LOW);
    pinMode(pin, OUTPUT);
  }
  pinMode(encoderPins[0], INPUT_PULLUP);
  pinMode(encoderPins[1], INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(encoderPins[0]), countLeft, FALLING);
  attachInterrupt(digitalPinToInterrupt(encoderPins[1]), countRight, FALLING);
  Serial.begin(115200);
}

void loop() {
  if (Serial.available()) {
    char command = Serial.read();
    if (command == 'x') {
      stopMotors("STOPPED");
    } else if (!running && millis() - stoppedMs >= 500 &&
               (command == 'a' || command == 'b')) {
      startMotors(command == 'b');
    }
  }
  if (!running) return;

  uint32_t nowMs = millis();
  if (nowMs - startedMs >= runMs) {
    stopMotors("STOPPED");
    return;
  }

  uint32_t elapsedMs = nowMs - updatedMs;
  if (elapsedMs >= 20) {
    updatedMs = nowMs;
    uint32_t last[2], period[2];
    noInterrupts();
    for (uint8_t side = 0; side < 2; ++side) {
      last[side] = lastEdgeUs[side];
      period[side] = edgePeriodUs[side];
    }
    interrupts();

    float speed[2] = {};
    uint32_t nowUs = micros();
    for (uint8_t side = 0; side < 2; ++side) {
      uint32_t age = nowUs - last[side];
      if (nowMs - startedMs >= 1000 &&
          (last[side] == 0 || age >= encoderTimeoutUs)) {
        stopMotors(side == 0 ? "STOP: no left encoder" : "STOP: no right encoder");
        return;
      }
      if (period[side] != 0 && age < encoderTimeoutUs) {
        float cmPerEdge = PI * wheelDiameterCm[side] / fallingEdgesPerTurn[side];
        speed[side] = cmPerEdge * 1000000.0f / max(age, period[side]);
      }
      if (speed[side] > 25.0f) {
        stopMotors("STOP: measured speed above 25 cm/s");
        Serial.print(side == 0 ? "Left encoder: " : "Right encoder: ");
        Serial.print(speed[side], 1);
        Serial.print(" cm/s, ");
        Serial.print(period[side]);
        Serial.println(" us between pulses");
        return;
      }

      float error = targetCmPerSec - speed[side];
      float dt = elapsedMs / 1000.0f;
      integral[side] = constrain(integral[side] + 0.025f * error * dt, -0.20f, 0.20f);
      float requested = constrain(0.40f + 0.012f * error + integral[side], 0.0f, 0.60f);
      duty[side] = min(requested, duty[side] + 0.9f * dt);
    }

    if (nowMs - reportedMs >= 200 && Serial.availableForWrite() >= 40) {
      reportedMs = nowMs;
      Serial.print("L ");
      Serial.print(speed[0], 1);
      Serial.print("  R ");
      Serial.print(speed[1], 1);
      Serial.println(" cm/s");
    }
  }

  uint32_t phase = (micros() - pwmStartUs) % pwmPeriodUs;
  for (uint8_t side = 0; side < 2; ++side) {
    digitalWrite(enablePins[side], phase < duty[side] * pwmPeriodUs ? HIGH : LOW);
  }
}
