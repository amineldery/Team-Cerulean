#include <Arduino.h>

// UT12 battery ADC loopback. Arduino Due Programming Port, 115200 baud.
// Power the Due by USB with robot power off and jumper unused DAC0 to unused A3.
// The DAC supplies a scaled voltage directly to the ADC. This exercises the
// ADC, rolling average, fault timer, and restart logic with one jumper.

constexpr uint8_t SENSE_PIN = A3;
constexpr uint8_t SOURCE_PIN = DAC0;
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

struct BatteryMonitor;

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
  uint32_t faultAtMs = 0;
  bool lowActive = false;
  bool fault = false;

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
      faultAtMs = now;
      fault = true;
    }
  }

  bool requestRestart() {
    if (!fault || average < RESTART_V) return false;
    fault = false;
    return true;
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
  Serial.println("UT12 battery ADC loopback | DAC0 to A3 | 8 Hz");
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

  holdVoltage(monitor, settings[1], 3300);
  const uint32_t lowDuration = monitor.faultAtMs - monitor.lowSinceMs;
  const bool tripped = monitor.fault && nearTarget(monitor.average, targets[1]) && lowDuration >= LOW_HOLD_MS &&
                       lowDuration - LOW_HOLD_MS <= FAULT_LIMIT_MS;
  Serial.print("6.4 V input | average=");
  Serial.print(monitor.average, 3);
  Serial.print(" V");
  if (monitor.fault) {
    Serial.print(" | FAULT after ");
    Serial.print(lowDuration);
    Serial.print(" ms below 6.6 V");
  } else {
    Serial.print(" | FAULT missing");
  }
  showVerdict(tripped);

  holdVoltage(monitor, settings[2], 1200);
  const bool blocked = !monitor.requestRestart() && monitor.fault && nearTarget(monitor.average, targets[2]) &&
                       monitor.average >= FAULT_V && monitor.average < RESTART_V;
  Serial.print("6.65 V input | average=");
  Serial.print(monitor.average, 3);
  Serial.print(monitor.fault ? " V | restart BLOCKED" : " V | restart NOT blocked");
  showVerdict(blocked);

  holdVoltage(monitor, settings[3], 1200);
  const bool allowed = monitor.requestRestart() && !monitor.fault && nearTarget(monitor.average, targets[3]) &&
                       monitor.average >= RESTART_V;
  Serial.print("6.75 V input | average=");
  Serial.print(monitor.average, 3);
  Serial.print(allowed ? " V | restart ALLOWED" : " V | restart BLOCKED");
  showVerdict(allowed);

  analogWrite(SOURCE_PIN, 0);
  Serial.println(healthy && tripped && blocked && allowed
                     ? "UT12 battery ADC loopback: 4/4 PASS"
                     : "UT12 battery ADC loopback: FAIL");
}

void setup() {
  analogReadResolution(12);
  analogWriteResolution(12);
  Serial.begin(115200);
  Serial.println("UT12 battery ADC loopback ready. Send b once.");
  Serial.println("Readings are pack-equivalent volts using the nominal divider ratio.");
}

void loop() {
  if (Serial.read() == 'b') runBatteryAdcCheck();
}
