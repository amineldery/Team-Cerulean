#include <Arduino.h>

// UT12 battery hardware loopback. Arduino Due Programming Port, 115200 baud.
// Power the Due by USB with robot power off. Use one jumper from DAC0 to A3.
// The DAC drives a real ADC input. D26 is verified by pin readback; both motor
// PWM outputs stay LOW. The timed-run state and restart requests are injected.

constexpr uint8_t SENSE_PIN = A3;
constexpr uint8_t SOURCE_PIN = DAC0;
constexpr uint8_t MOTOR_ENABLE = 26;
constexpr uint8_t MOTOR_PWM_LEFT = 6;
constexpr uint8_t MOTOR_PWM_RIGHT = 7;
constexpr int DAC_MAX = 4095;
constexpr float ADC_REFERENCE_V = 3.3f;
constexpr float DIVIDER_RATIO = 1.2f / (2.2f + 1.2f);
constexpr float CAL_TOLERANCE_V = 0.012f;
constexpr float TEST_TOLERANCE_V = 0.035f;

constexpr uint32_t SAMPLE_PERIOD_MS = 125;
constexpr uint32_t LOW_HOLD_MS = 2000;
constexpr uint32_t FAULT_LIMIT_MS = 100;
constexpr uint8_t SAMPLE_COUNT = 8;
constexpr float FAULT_V = 6.6f;
constexpr float RESTART_V = 6.7f;

enum class RestartResult : uint8_t { NoFault, TimedRun, LowBattery, Allowed };

struct BatteryMonitor;

bool motorEnableIsHigh() {
  const PinDescription& pin = g_APinDescription[MOTOR_ENABLE];
  return (pin.pPort->PIO_PDSR & pin.ulPin) != 0;
}

void disableMotorEnable() {
  digitalWrite(MOTOR_ENABLE, LOW);
}

float readPackEquivalent() {
  uint32_t sum = 0;
  for (uint8_t sample = 0; sample < 4; ++sample) sum += analogRead(SENSE_PIN);
  return (sum / 4.0f) * ADC_REFERENCE_V / 4095.0f / DIVIDER_RATIO;
}

struct BatteryMonitor {
  float samples[SAMPLE_COUNT] = {};
  float average = 0;
  uint8_t nextSample = 0;
  uint8_t samplesTaken = 0;
  uint32_t lastSampleMs = 0;
  uint32_t lowSinceMs = 0;
  uint32_t motorOffAtMs = 0;
  bool lowActive = false;
  bool motorOffObserved = false;
  bool fault = false;
  bool runActive = false;

  void update() {
    const uint32_t sampleStartedMs = millis();
    if (sampleStartedMs - lastSampleMs >= SAMPLE_PERIOD_MS) {
      lastSampleMs = sampleStartedMs;
      samples[nextSample] = readPackEquivalent();
      nextSample = (nextSample + 1) % SAMPLE_COUNT;
      if (samplesTaken < SAMPLE_COUNT) ++samplesTaken;

      float sum = 0;
      for (uint8_t i = 0; i < samplesTaken; ++i) sum += samples[i];
      average = sum / samplesTaken;
      if (samplesTaken == SAMPLE_COUNT && average < FAULT_V) {
        if (!lowActive) lowSinceMs = millis();
        lowActive = true;
      } else {
        lowActive = false;
      }
    }

    const uint32_t now = millis();
    if (!fault && lowActive && now - lowSinceMs >= LOW_HOLD_MS) {
      disableMotorEnable();
      fault = true;
    }
    if (fault && !motorOffObserved && !motorEnableIsHigh()) {
      motorOffAtMs = millis();
      motorOffObserved = true;
    }
  }

  RestartResult requestRestart() {
    if (!fault) return RestartResult::NoFault;
    if (runActive) return RestartResult::TimedRun;
    if (average < RESTART_V) return RestartResult::LowBattery;
    fault = false;
    return RestartResult::Allowed;
  }
};

int findDacCode(float wanted) {
  int low = 0;
  int high = DAC_MAX;
  while (low <= high) {
    const int candidate = low + (high - low) / 2;
    analogWrite(SOURCE_PIN, candidate);
    delay(4);
    const float measured = readPackEquivalent();
    if (fabsf(measured - wanted) <= CAL_TOLERANCE_V) return candidate;
    if (measured < wanted) low = candidate + 1;
    else high = candidate - 1;
  }
  return -1;
}

void holdVoltage(BatteryMonitor& monitor, int code, uint32_t durationMs) {
  analogWrite(SOURCE_PIN, code);
  const uint32_t started = millis();
  do {
    monitor.update();
    delay(1);
  } while (millis() - started < durationMs);
}

bool nearTarget(float measured, float wanted) {
  return fabsf(measured - wanted) <= TEST_TOLERANCE_V;
}

void showVerdict(bool ok) {
  Serial.println(ok ? " | PASS" : " | FAIL");
}

void runBatteryAdcCheck() {
  const float targets[] = {7.4f, 6.4f, 6.65f, 6.75f};
  int settings[4];
  Serial.println("UT12 battery hardware loopback | DAC0 to A3 | 8 Hz");
  for (uint8_t i = 0; i < 4; ++i) {
    settings[i] = findDacCode(targets[i]);
    if (settings[i] < 0) {
      analogWrite(SOURCE_PIN, 0);
      Serial.print("Cannot reach target ");
      Serial.print(targets[i], 2);
      Serial.println(" V | check the DAC0-to-A3 jumper");
      return;
    }
  }

  BatteryMonitor monitor;
  monitor.lastSampleMs = millis();

  holdVoltage(monitor, settings[0], 1200);
  const bool healthy = monitor.samplesTaken == SAMPLE_COUNT && !monitor.fault &&
                       nearTarget(monitor.average, targets[0]);
  Serial.print("7.4 V input | average=");
  Serial.print(monitor.average, 3);
  Serial.print(monitor.fault ? " V | FAULT" : " V | IDLE");
  showVerdict(healthy);

  monitor.runActive = true;
  digitalWrite(MOTOR_ENABLE, HIGH);
  delayMicroseconds(20);
  if (!motorEnableIsHigh()) {
    disableMotorEnable();
    analogWrite(SOURCE_PIN, 0);
    Serial.println("Cannot run: D26 did not read HIGH before the voltage step.");
    return;
  }
  Serial.println("Timed run injected | D26 readback HIGH | motor PWM LOW");

  holdVoltage(monitor, settings[1], 3300);
  const bool pinOff = monitor.motorOffObserved && !motorEnableIsHigh();
  const uint32_t lowDuration = monitor.motorOffAtMs - monitor.lowSinceMs;
  const bool tripped = monitor.fault && pinOff && nearTarget(monitor.average, targets[1]) &&
                       lowDuration >= LOW_HOLD_MS && lowDuration - LOW_HOLD_MS <= FAULT_LIMIT_MS;
  disableMotorEnable();
  Serial.print("6.4 V input | average=");
  Serial.print(monitor.average, 3);
  if (monitor.fault && pinOff) {
    Serial.print(" V | FAULT | D26=LOW after ");
    Serial.print(lowDuration);
    Serial.print(" ms below 6.6 V");
  } else {
    Serial.print(" V | FAULT and D26 LOW not both verified");
  }
  showVerdict(tripped);

  holdVoltage(monitor, settings[3], 1200);
  const bool runBlocked = monitor.requestRestart() == RestartResult::TimedRun &&
                          monitor.fault && !motorEnableIsHigh() && monitor.average >= RESTART_V &&
                          nearTarget(monitor.average, targets[3]);
  Serial.print("6.75 V input | average=");
  Serial.print(monitor.average, 3);
  Serial.print(runBlocked ? " V | restart BLOCKED during run" : " V | timed-run block not verified");
  showVerdict(runBlocked);

  monitor.runActive = false;
  holdVoltage(monitor, settings[2], 1200);
  const bool voltageBlocked = monitor.requestRestart() == RestartResult::LowBattery &&
                              monitor.fault && !motorEnableIsHigh() && monitor.average >= FAULT_V &&
                              nearTarget(monitor.average, targets[2]);
  Serial.print("6.65 V input | average=");
  Serial.print(monitor.average, 3);
  Serial.print(voltageBlocked ? " V | restart BLOCKED below 6.7 V" : " V | voltage block not verified");
  showVerdict(voltageBlocked);

  holdVoltage(monitor, settings[3], 1200);
  const bool allowed = monitor.requestRestart() == RestartResult::Allowed &&
                       !monitor.fault && !motorEnableIsHigh() && nearTarget(monitor.average, targets[3]);
  Serial.print("6.75 V input | average=");
  Serial.print(monitor.average, 3);
  Serial.print(allowed ? " V | restart ALLOWED after run" : " V | restart allowance not verified");
  showVerdict(allowed);

  analogWrite(SOURCE_PIN, 0);
  Serial.println(healthy && tripped && runBlocked && voltageBlocked && allowed
                     ? "UT12 battery hardware loopback: 5/5 PASS"
                     : "UT12 battery hardware loopback: FAIL");
}

void setup() {
  pinMode(MOTOR_ENABLE, OUTPUT);
  disableMotorEnable();
  pinMode(MOTOR_PWM_LEFT, OUTPUT);
  digitalWrite(MOTOR_PWM_LEFT, LOW);
  pinMode(MOTOR_PWM_RIGHT, OUTPUT);
  digitalWrite(MOTOR_PWM_RIGHT, LOW);
  pmc_enable_periph_clk(g_APinDescription[MOTOR_ENABLE].ulPeripheralId);
  analogReadResolution(12);
  analogWriteResolution(12);
  Serial.begin(115200);
  Serial.println("UT12 battery hardware loopback ready. Send b once.");
  Serial.println("Readings are pack-equivalent volts using the nominal divider ratio.");
}

void loop() {
  if (Serial.read() == 'b') runBatteryAdcCheck();
}
