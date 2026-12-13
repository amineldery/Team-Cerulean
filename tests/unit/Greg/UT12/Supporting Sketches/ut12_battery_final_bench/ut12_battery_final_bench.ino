#include <Arduino.h>

// UT12 R17: physical battery-sense divider, D26 cutoff and D22 restart.
// Keep robot motor power off. Power the Due from the Programming Port.
// The external test source drives the divider; only its midpoint goes to A3.
// Serial at 115200 baud: b shows the reading; g starts the guided test.

constexpr uint8_t BATTERY_PIN = A3;
constexpr uint8_t START_PIN = 22;
constexpr uint8_t MOTOR_ENABLE = 26;
constexpr uint8_t PWM_LEFT = 6;
constexpr uint8_t PWM_RIGHT = 7;
constexpr float DIVIDER = 1.2f / (2.2f + 1.2f);
constexpr float FAULT_V = 6.6f;
constexpr float RESTART_V = 6.7f;
constexpr uint32_t SAMPLE_MS = 125;
constexpr uint32_t HOLD_MS = 2000;
constexpr uint32_t FAULT_LIMIT_MS = 100;

enum class Stage : uint8_t {
  Ready, VoltageDrop, RecoveredDuringRun, BelowRestart, RecoveredAfterRun, Passed, Failed
};
enum class RestartResult : uint8_t { NoFault, RunActive, Undervoltage, Cleared };

Stage stage = Stage::Ready;
float readings[8] = {};
uint8_t sampleCount = 0;
uint8_t sampleIndex = 0;
float average = 0;
float newest = 0;
uint32_t lastSampleMs = 0;
uint32_t lowSinceMs = 0;
bool lowActive = false;
bool fault = false;
bool runActive = false;

bool motorEnableHigh() {
  const PinDescription& pin = g_APinDescription[MOTOR_ENABLE];
  return (pin.pPort->PIO_PDSR & pin.ulPin) != 0;
}

void motorsOff() {
  digitalWrite(MOTOR_ENABLE, LOW);
  digitalWrite(PWM_LEFT, LOW);
  digitalWrite(PWM_RIGHT, LOW);
}

void printAverage() {
  Serial.print(" | measured pack equivalent=");
  Serial.print(average, 3);
  Serial.print(" V");
}

void fail(const char* reason) {
  motorsOff();
  stage = Stage::Failed;
  runActive = false;
  Serial.print("UT12 battery hardware: FAIL | ");
  Serial.println(reason);
}

void sampleBattery() {
  const uint32_t now = millis();
  if (now - lastSampleMs < SAMPLE_MS) return;
  lastSampleMs = now;
  uint32_t counts = 0;
  for (uint8_t i = 0; i < 4; ++i) counts += analogRead(BATTERY_PIN);
  newest = counts * (3.3f / (4.0f * 4095.0f * DIVIDER));
  readings[sampleIndex] = newest;
  sampleIndex = (sampleIndex + 1) % 8;
  if (sampleCount < 8) ++sampleCount;

  float sum = 0;
  for (uint8_t i = 0; i < sampleCount; ++i) sum += readings[i];
  average = sum / sampleCount;
  if (sampleCount == 8 && average < FAULT_V) {
    if (!lowActive) lowSinceMs = millis();
    lowActive = true;
  } else {
    lowActive = false;
  }
}

bool settledNear(float target) {
  return sampleCount == 8 && fabsf(average - target) <= 0.08f &&
         fabsf(newest - average) <= 0.04f;
}

bool startPressed() {
  static int stable = HIGH, lastRaw = HIGH;
  static uint32_t changedAt = 0;
  const int raw = digitalRead(START_PIN);
  if (raw != lastRaw) {
    lastRaw = raw;
    changedAt = millis();
  }
  if (raw == stable || millis() - changedAt < 50) return false;
  stable = raw;
  return stable == LOW;
}

RestartResult requestRestart() {
  if (!fault) return RestartResult::NoFault;
  if (runActive) return RestartResult::RunActive;
  if (average < RESTART_V) return RestartResult::Undervoltage;
  fault = false;
  return RestartResult::Cleared;
}

void beginCheck() {
  if (stage != Stage::Ready && stage != Stage::Passed && stage != Stage::Failed) return;
  if (!settledNear(7.4f)) {
    Serial.print("Set the divider input to 7.4 V, wait, and send g again");
    printAverage();
    Serial.println();
    return;
  }
  fault = false;
  runActive = true;
  digitalWrite(MOTOR_ENABLE, HIGH);
  delayMicroseconds(20);
  if (!motorEnableHigh()) {
    fail("D26 never read HIGH at the start.");
    return;
  }
  stage = Stage::VoltageDrop;
  Serial.print("1/5 | D26 HIGH from physical pin readback");
  printAverage();
  Serial.println(" | PASS");
  Serial.println("Set the divider input to 6.4 V. Wait for the fault result.");
}

void checkCutoff() {
  if (stage != Stage::VoltageDrop) return;
  if (!fault) {
    if (!motorEnableHigh()) {
      fail("D26 went LOW before the battery fault.");
      return;
    }
    if (!lowActive || millis() - lowSinceMs < HOLD_MS) return;
    motorsOff();
    fault = true;
  }
  const bool disabled = !motorEnableHigh();
  const uint32_t elapsed = millis() - lowSinceMs;
  if (elapsed > HOLD_MS + FAULT_LIMIT_MS) {
    fail("D26 did not read LOW within 100 ms of the two-second hold.");
    return;
  }
  if (!disabled) return;
  if (!settledNear(6.4f)) {
    fail("The ADC reading at cutoff was outside the 6.4 V test window.");
    return;
  }
  Serial.print("2/5 | FAULT and physical D26 LOW after ");
  Serial.print(elapsed);
  Serial.print(" ms below 6.6 V");
  printAverage();
  Serial.println(" | PASS");
  stage = Stage::RecoveredDuringRun;
  Serial.println("Set 6.75 V, wait for b to show 6.7 V or higher, then press the D22 start button.");
}

void checkStartButton() {
  if (!startPressed()) return;
  if (stage == Stage::RecoveredDuringRun || stage == Stage::RecoveredAfterRun) {
    if (!settledNear(6.75f) || average < RESTART_V) {
      Serial.print("Wait for the recovered voltage to settle");
      printAverage();
      Serial.println();
      return;
    }
    if (stage == Stage::RecoveredDuringRun) {
      if (requestRestart() != RestartResult::RunActive || !fault || motorEnableHigh()) {
        fail("The physical start request did not stay blocked during the run.");
        return;
      }
      Serial.print("3/5 | D22 restart BLOCKED during timed run");
      printAverage();
      Serial.println(" | PASS");
      runActive = false;
      stage = Stage::BelowRestart;
      Serial.println("Bench run ended. Set 6.65 V, wait for b to show below 6.7 V, then press start.");
      return;
    }
    if (requestRestart() != RestartResult::Cleared || fault || motorEnableHigh()) {
      fail("The physical start request did not clear FAULT after the run.");
      return;
    }
    Serial.print("5/5 | D22 restart ALLOWED after run");
    printAverage();
    Serial.println(" | PASS");
    stage = Stage::Passed;
    Serial.println("UT12 battery hardware: 5/5 PASS");
  } else if (stage == Stage::BelowRestart) {
    if (!settledNear(6.65f) || average < FAULT_V || average >= RESTART_V) {
      Serial.print("Wait for the average to settle between 6.6 V and 6.7 V");
      printAverage();
      Serial.println();
      return;
    }
    if (requestRestart() != RestartResult::Undervoltage || !fault || motorEnableHigh()) {
      fail("The physical start request did not stay blocked below 6.7 V.");
      return;
    }
    Serial.print("4/5 | D22 restart BLOCKED below 6.7 V");
    printAverage();
    Serial.println(" | PASS");
    stage = Stage::RecoveredAfterRun;
    Serial.println("Set 6.75 V again, let the average settle, then press start.");
  }
}

void setup() {
  pinMode(PWM_LEFT, OUTPUT);
  pinMode(PWM_RIGHT, OUTPUT);
  pinMode(MOTOR_ENABLE, OUTPUT);
  motorsOff();
  pmc_enable_periph_clk(g_APinDescription[MOTOR_ENABLE].ulPeripheralId);
  pinMode(START_PIN, INPUT_PULLUP);
  analogReadResolution(12);
  Serial.begin(115200);
  Serial.println("UT12 battery hardware test | A3 divider | D22 start | D26 motor-enable");
  Serial.println("Set divider input to 7.4 V. Send b to read, then g to begin.");
}

void loop() {
  sampleBattery();
  checkCutoff();
  checkStartButton();
  const int command = Serial.read();
  if (command == 'b') {
    Serial.print("Battery");
    printAverage();
    Serial.println();
  } else if (command == 'g') {
    beginCheck();
  }
}
