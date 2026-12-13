#include <Arduino.h>

// UT12 handler-fault bench test. Arduino Due Programming Port, 115200 baud.
// Keep robot motor power off. Send f for all seven injected handler faults.
// The fault transition and motor shutdown match ut12_watchdog_battery.ino.
// The battery input is excluded to isolate the handler-fault path.

constexpr uint8_t MOTOR_ENABLE = 26;
constexpr uint8_t LEFT_PWM = 6;
constexpr uint8_t RIGHT_PWM = 7;
constexpr uint32_t LIMIT_US = 100000;
constexpr uint32_t ENABLE_SETTLE_US = 1000;

enum SysState : uint8_t { ST_IDLE, ST_RUN, ST_FAULT };
enum Status : uint8_t { OK, ERR_SENSOR };
const char* const HANDLERS[] = {
    "", "motors", "IMU", "line follower", "ToF", "ultrasonic", "IR/Sharp", "LED link"
};
constexpr uint8_t HANDLER_COUNT = sizeof(HANDLERS) / sizeof(HANDLERS[0]) - 1;

SysState sys = ST_IDLE;
Status faultCause = OK;
uint8_t injected = 0;

Status stubHandler(uint8_t handler) {
  return injected == handler ? ERR_SENSOR : OK;
}

void motorsOff() {
  digitalWrite(MOTOR_ENABLE, LOW);
  analogWrite(LEFT_PWM, 0);
  analogWrite(RIGHT_PWM, 0);
}

void enterFault(Status cause) {
  motorsOff();
  sys = ST_FAULT;
  faultCause = cause;
}

uint8_t pollHandlerFaults() {
  if (sys == ST_FAULT) return 0;
  for (uint8_t handler = 1; handler <= HANDLER_COUNT; ++handler) {
    if (stubHandler(handler) != OK) {
      enterFault(ERR_SENSOR);
      return handler;
    }
  }
  return 0;
}

bool motorEnableIsHigh() {
  const PinDescription& pin = g_APinDescription[MOTOR_ENABLE];
  return (pin.pPort->PIO_PDSR & pin.ulPin) != 0;
}

bool checkHandler(uint8_t handler) {
  sys = ST_RUN;
  faultCause = OK;
  injected = 0;
  // PWM stays at zero. Only D26 is raised as the timing reference.
  digitalWrite(MOTOR_ENABLE, HIGH);
  const uint32_t enabledAt = micros();
  while (!motorEnableIsHigh() && micros() - enabledAt < ENABLE_SETTLE_US) {}

  if (!motorEnableIsHigh()) {
    motorsOff();
    Serial.print(HANDLERS[handler]);
    Serial.println(" | FAIL: D26 never read HIGH before injection");
    return false;
  }

  const uint32_t injectAt = micros();
  injected = handler;
  const uint8_t detected = pollHandlerFaults();
  while (motorEnableIsHigh() && micros() - injectAt < LIMIT_US) {}
  const bool motorOff = !motorEnableIsHigh();
  const uint32_t elapsedUs = micros() - injectAt;
  const bool fault = sys == ST_FAULT && faultCause == ERR_SENSOR && detected == handler;
  const bool passed = fault && motorOff && elapsedUs <= LIMIT_US;
  motorsOff();

  Serial.print(HANDLERS[handler]);
  Serial.print(fault ? " | state=FAULT" : " | FAULT not verified");
  Serial.print(motorOff ? " | D26=LOW after " : " | D26 never read LOW after ");
  Serial.print(elapsedUs);
  Serial.println(passed ? " us | PASS" : " us | FAIL");
  return passed;
}

void setup() {
  pinMode(MOTOR_ENABLE, OUTPUT);
  motorsOff();
  pmc_enable_periph_clk(g_APinDescription[MOTOR_ENABLE].ulPeripheralId);
  Serial.begin(115200);
  Serial.println("UT12 handler fault test. Send f once for seven checks.");
}

void loop() {
  if (Serial.read() != 'f') return;
  uint8_t passed = 0;
  for (uint8_t handler = 1; handler <= HANDLER_COUNT; ++handler) {
    if (checkHandler(handler)) ++passed;
  }
  Serial.print("UT12 handler faults: ");
  Serial.print(passed);
  Serial.println(passed == HANDLER_COUNT ? "/7 PASS" : "/7 FAIL");
}
