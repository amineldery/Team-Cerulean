// UT1 Arduino Due diagnostic. Support the chassis with ALL wheels clear.
// Motor wiring matches UT1. Use 'a' for two short pulses or 'x' to stop.
// Encoder counts are comparative bench data. The wheels are unloaded.

const uint8_t enablePins[] = {6, 7};
const uint8_t directionPins[] = {4, 5};
const uint8_t encoderPins[] = {2, 3};
const uint8_t sideCount = 2;
const uint32_t pulseMs = 1500;
const uint32_t restMs = 1000;
const uint32_t shortFilterUs = 2000;
const uint32_t ut1FilterUs = 10000;

struct Encoder {
  volatile uint32_t edges, ut1Edges;
  volatile uint32_t lastEdgeUs, lastUt1EdgeUs;
  volatile uint8_t level, ut1Level;
};
Encoder encoders[sideCount] = {};

enum Stage : uint8_t { IDLE, PWM_PULSE, REST, DIRECT_PULSE };
Stage stage = IDLE;
uint32_t stageStartMs = 0;

void readEdge(uint8_t side) {
  const uint32_t now = micros();
  uint8_t highs = 0;
  for (uint8_t i = 0; i < 3; ++i) {
    highs += digitalRead(encoderPins[side]) == HIGH;
    if (i < 2) delayMicroseconds(7);
  }
  const uint8_t level = highs >= 2 ? HIGH : LOW;
  Encoder &encoder = encoders[side];
  if (level != encoder.level && now - encoder.lastEdgeUs >= shortFilterUs) {
    encoder.level = level;
    encoder.lastEdgeUs = now;
    ++encoder.edges;
  }
  if (level != encoder.ut1Level && now - encoder.lastUt1EdgeUs >= ut1FilterUs) {
    encoder.ut1Level = level;
    encoder.lastUt1EdgeUs = now;
    ++encoder.ut1Edges;
  }
}

void leftEdge() { readEdge(0); }
void rightEdge() { readEdge(1); }

void stopMotors() {
  for (uint8_t pin : enablePins) {
    pinMode(pin, OUTPUT);  // Return the PWM pins to GPIO before pulling enable low.
    digitalWrite(pin, LOW);
  }
}

void startPulse(Stage next) {
  Serial.println(next == PWM_PULSE ? F("Hardware PWM 255 pulse") : F("Direct enable HIGH pulse"));
  noInterrupts();
  for (uint8_t i = 0; i < sideCount; ++i) {
    Encoder &encoder = encoders[i];
    encoder.edges = 0;
    encoder.ut1Edges = 0;
    encoder.lastEdgeUs = 0;
    encoder.lastUt1EdgeUs = 0;
    encoder.level = digitalRead(encoderPins[i]);
    encoder.ut1Level = encoder.level;
  }
  interrupts();

  stage = next;
  stageStartMs = millis();
  for (uint8_t pin : enablePins) {
    if (next == PWM_PULSE) analogWrite(pin, 255);
    else digitalWrite(pin, HIGH);
  }
}

void finishPulse() {
  uint32_t edges[sideCount], ut1Edges[sideCount];
  noInterrupts();
  for (uint8_t i = 0; i < sideCount; ++i) {
    edges[i] = encoders[i].edges;
    ut1Edges[i] = encoders[i].ut1Edges;
  }
  interrupts();
  stopMotors();

  Serial.print(stage == PWM_PULSE ? F("PWM 255") : F("Direct HIGH"));
  Serial.print(F(" | edge counts L/R "));
  Serial.print(edges[0]); Serial.print('/'); Serial.print(edges[1]);
  Serial.print(F(" | UT1-filtered L/R "));
  Serial.print(ut1Edges[0]); Serial.print('/'); Serial.println(ut1Edges[1]);

  stage = stage == PWM_PULSE ? REST : IDLE;
  stageStartMs = millis();
  if (stage == IDLE) Serial.println(F("Done. Motors off."));
}

void setup() {
  stopMotors();
  for (uint8_t pin : directionPins) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, HIGH);
  }
  for (uint8_t pin : encoderPins) pinMode(pin, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(encoderPins[0]), leftEdge, CHANGE);
  attachInterrupt(digitalPinToInterrupt(encoderPins[1]), rightEdge, CHANGE);
  analogWriteResolution(8);
  Serial.begin(115200);
  Serial.println(F("UT1 motor output check. Lift all wheels. a = run, x = stop."));
}

void loop() {
  const int command = Serial.read();
  if (command == 'x') {
    stopMotors();
    stage = IDLE;
    Serial.println(F("Stopped."));
  } else if (command == 'a' && stage == IDLE) {
    startPulse(PWM_PULSE);
  }

  const uint32_t elapsed = millis() - stageStartMs;
  if ((stage == PWM_PULSE || stage == DIRECT_PULSE) && elapsed >= pulseMs) {
    finishPulse();
  } else if (stage == REST && elapsed >= restMs) {
    startPulse(DIRECT_PULSE);
  }
}
