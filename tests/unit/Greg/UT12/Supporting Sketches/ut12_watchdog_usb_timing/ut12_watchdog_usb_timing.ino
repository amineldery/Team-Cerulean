#include <Arduino.h>

// UT12 watchdog bench test. Arduino Due Programming Port, 115200 baud.
// Keep motor power off. Send w once to run ten real watchdog resets.
// The crystal-clocked RTT and backup registers span the processor reset.

constexpr uint8_t MOTOR_ENABLE = 26;
constexpr uint8_t LEFT_PWM = 6;
constexpr uint8_t RIGHT_PWM = 7;
constexpr uint32_t TRIALS = 10;
constexpr uint32_t LIMIT_US = 300000;
constexpr uint32_t RTT_PRESCALER = 128;
constexpr uint32_t TICKS_PER_SECOND = 32768 / RTT_PRESCALER;
constexpr uint32_t WATCHDOG_RESET_TYPE = 2;
constexpr uint32_t SERIES_MARKER = 0x55543132;
constexpr uint8_t MARKER_REG = 7;
constexpr uint8_t TRIAL_REG = 6;
constexpr uint8_t PASS_REG = 5;
constexpr uint8_t START_TICK_REG = 4;

enum class State : uint8_t { Idle, Fault };
State state = State::Idle;

uint32_t bootTick;
uint32_t bootPrescaler;
bool bootUsedCrystal;
bool bootWasWatchdog;

uint32_t readRtt() {
  uint32_t sample, next = RTT->RTT_VR;
  do {
    sample = next;
    next = RTT->RTT_VR;
  } while (sample != next);
  return sample;
}

bool slowClockUsesCrystal() {
  return (SUPC->SUPC_SR & SUPC_SR_OSCSEL) != 0;
}

// The SAM Arduino core calls this before its board initialization.
void watchdogSetup() {
  bootTick = readRtt();
  bootPrescaler = RTT->RTT_MR & RTT_MR_RTPRES_Msk;
  bootUsedCrystal = slowClockUsesCrystal();
  bootWasWatchdog =
      ((RSTC->RSTC_SR & RSTC_SR_RSTTYP_Msk) >> RSTC_SR_RSTTYP_Pos) == WATCHDOG_RESET_TYPE;
  watchdogEnable(250);
}

void disableMotors() {
  digitalWrite(MOTOR_ENABLE, LOW);
  analogWrite(LEFT_PWM, 0);
  analogWrite(RIGHT_PWM, 0);
}

bool motorEnableIsLow() {
  const PinDescription& pin = g_APinDescription[MOTOR_ENABLE];
  return (pin.pPort->PIO_OSR & pin.ulPin) != 0 &&
         (pin.pPort->PIO_PDSR & pin.ulPin) == 0;
}

void startTrial(uint32_t trial, uint32_t passes) {
  Serial.print("Forcing watchdog stall ");
  Serial.print(trial);
  Serial.println("/10");
  Serial.flush();

  noInterrupts();
  GPBR->SYS_GPBR[TRIAL_REG] = trial;
  GPBR->SYS_GPBR[PASS_REG] = passes;
  // This timestamp is taken before the final watchdog refresh. The next boot
  // timestamp comes after the reset, so their interval bounds reset latency.
  GPBR->SYS_GPBR[START_TICK_REG] = readRtt();
  GPBR->SYS_GPBR[MARKER_REG] = SERIES_MARKER;
  watchdogReset();
  while (true) {}
}

void handleReboot() {
  if (GPBR->SYS_GPBR[MARKER_REG] != SERIES_MARKER) return;
  GPBR->SYS_GPBR[MARKER_REG] = 0;

  const uint32_t trial = GPBR->SYS_GPBR[TRIAL_REG];
  uint32_t passes = GPBR->SYS_GPBR[PASS_REG];
  const uint32_t elapsedTicks = bootTick - GPBR->SYS_GPBR[START_TICK_REG];
  if (!bootWasWatchdog || trial < 1 || trial > TRIALS || passes >= trial ||
      !bootUsedCrystal || bootPrescaler != RTT_PRESCALER ||
      elapsedTicks == 0 || elapsedTicks > TICKS_PER_SECOND) {
    Serial.println("Series stopped: watchdog reset or retained timer could not be verified.");
    return;
  }

  // One extra RTT tick covers counter quantization. Round up to microseconds,
  // then include 1 ms margin for slow-crystal tolerance and synchronization.
  const uint32_t upperUs =
      ((elapsedTicks + 1) * 1000000UL + TICKS_PER_SECOND - 1) / TICKS_PER_SECOND + 1000;
  const bool safeState = state == State::Fault && motorEnableIsLow();
  const bool passed = upperUs <= LIMIT_US && safeState;
  if (passed) ++passes;

  Serial.print("Trial ");
  Serial.print(trial);
  Serial.print("/10 | last refresh to early boot <= ");
  Serial.print(upperUs);
  Serial.print(" us | reset=WATCHDOG | state=FAULT | D26=");
  Serial.print(safeState ? "LOW" : "LOW not verified");
  Serial.println(passed ? " | PASS" : " | FAIL");

  if (trial < TRIALS && safeState) {
    watchdogReset();
    delay(100);
    startTrial(trial + 1, passes);
  }
  Serial.print("UT12 watchdog timing: ");
  Serial.print(passes);
  Serial.println(passes == TRIALS ? "/10 PASS" : "/10 FAIL");
}

void setup() {
  pinMode(MOTOR_ENABLE, OUTPUT);
  disableMotors();
  pmc_enable_periph_clk(g_APinDescription[MOTOR_ENABLE].ulPeripheralId);
  if (bootWasWatchdog) state = State::Fault;
  Serial.begin(115200);
  handleReboot();
  Serial.println("UT12 watchdog timing ready. Send w once for 10 resets.");
}

void loop() {
  watchdogReset();
  if (Serial.read() != 'w') return;

  if (!slowClockUsesCrystal()) {
    SUPC->SUPC_CR = SUPC_CR_KEY(0xA5) | SUPC_CR_XTALSEL_CRYSTAL_SEL;
    const uint32_t startedAt = millis();
    while (!slowClockUsesCrystal() && millis() - startedAt < 5000) watchdogReset();
  }
  if (!slowClockUsesCrystal()) {
    Serial.println("Cannot time resets: 32.768 kHz crystal did not start.");
    return;
  }

  RTT->RTT_MR = RTT_MR_RTPRES(RTT_PRESCALER) | RTT_MR_RTTRST;
  delay(25);
  if (readRtt() == 0) {
    Serial.println("Cannot time resets: retained timer did not advance.");
    return;
  }
  if (!motorEnableIsLow()) {
    Serial.println("Cannot start: D26 LOW could not be verified.");
    return;
  }
  startTrial(1, 0);
}
