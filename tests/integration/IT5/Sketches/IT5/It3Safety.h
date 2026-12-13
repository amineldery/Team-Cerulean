#pragma once
// SYSC 4805 Team Cerulean - safety layer (from IT3, used by IT4 and IT5). Requirements R12, R14, R15, R16, R17;
// transitions T12 (E_STOP), T14 (FAULT). Contents: left VMA330 IR E_STOP with motor-noise glitch filter, dual VL53L1X
// ToF on two software I2C buses (src/, adapted Pololu library), battery monitor (A3, 8 Hz, mean of 8, 2 s below the
// cut-off -> FAULT), hardware watchdog (250 ms) with FAULT on a watchdog reboot. Every handler returns a status code.

#include "src/SoftTofWire.h"
#include "src/VL53L1X.h"

void stopMotors();
void enterFault(const char* message);
bool it5HandleEStop(const char* reason);   // IT5: E_STOP state instead of FAULT during a run
bool it5HandleTofFault(const char* reason);

// Check these against the physical robot before supplying motor power.
constexpr uint8_t IT3_IR[] = {51, 44};
constexpr uint8_t IT3_TOF_SDA[] = {36, 38};
constexpr uint8_t IT3_TOF_SCL[] = {37, 39};
// Match the earlier single-sensor bench profile; leave time between ranges.
constexpr uint32_t IT3_TOF_BUDGET_US = 33000;
constexpr uint32_t IT3_TOF_PERIOD_MS = 50;
constexpr uint32_t IT3_TOF_ALTERNATING_BUDGET_US = 20000;
constexpr uint32_t IT3_TOF_SHOT_TIMEOUT_MS = 55;
constexpr uint32_t IT3_TOF_STALE_MS = 120;   // 75 -> 120 (2026-12-07): leaves room for one discarded sample per side
// 2026-12-07 after IT4 S15/S16: the right ToF faulted mid-run on a single corrupted read (raw status 3 'NOVHVVALUEFOUND',
// raw distance 64351 mm; once an I2C read error). One bad read per side is now discarded and the shot retried;
// two in a row is still a FAULT (R16), and the stale limit still bounds a silent sensor.
constexpr uint8_t IT3_TOF_BAD_LIMIT = 3;   // IT5 2026-12-09 (Amin's choice): was 2. The right ToF returns status 3 / 64351 mm
// twice in a row when the motors switch on or off (U test 19:04, run 01 DONE). Each bad read is retried at once
// (~20-25 ms per shot), so a dead sensor still faults ~50-75 ms after its first bad read (R16: 100 ms).
constexpr uint16_t IT3_TOF_MAX_SANE_MM = 6000;
constexpr uint8_t IT3_TOF_HW_RUN_LIMIT = 40;   // consecutive status-3 samples per side (~1 s alternating)
uint16_t it3TofHwRun[2]{}, it3TofHwTotal[2]{};
uint8_t it3TofBadRun[2]{};
uint32_t it3TofGlitchCount[2]{};
// Due D6 is PWML7 and D7 is PWML6. Force these physical outputs LOW on IR.
constexpr uint32_t IT3_MOTOR_PWM_OVERRIDE = PWM_OOV_OOVL7 | PWM_OOV_OOVL6;
constexpr uint8_t IT3_START = 22;  // Active LOW to common GND.
constexpr uint8_t IT3_BATTERY = A3;
constexpr float IT3_PACK_SCALE = 4.70f;   // IT5 2026-12-09 18:4x: meter 7.15 V vs firmware 10.06 V at 6.612 -> 6.612*7.15/10.06 = 4.70.
// History below: this divider reading has drifted between sessions (5.51, 6.612, now 4.70). Re-check with a meter before scored runs.  // 47.5k/10k divider (nominal 5.75). 2026-12-06 trim was 5.51 (meter 7.48 V vs firmware 7.811 V).
// 2026-12-07: raised 20% (5.51 -> 6.612) at the team's request. Firmware read 5.82-6.16 V vs meter 7.44 V pack / ~1.3 V at A3;
// Due 3.3 V rail not yet measured, so the root cause of the ADC shortfall is unconfirmed. Re-check against a meter.
constexpr uint32_t IT3_WATCHDOG_MARKER = 0x49543357;
constexpr uint32_t IT3_BATTERY_LOCK_MARKER = 0x49543342;
constexpr uint32_t IT3_RTT_PRESCALER = 128;
constexpr uint32_t IT3_RTT_HZ = 32768 / IT3_RTT_PRESCALER;

SoftTofWire it3TofBus[] = {{IT3_TOF_SDA[0], IT3_TOF_SCL[0]}, {IT3_TOF_SDA[1], IT3_TOF_SCL[1]}};
VL53L1X it3Tof[2];
volatile bool it3Enabled = false;
bool it3TofInitialized = false, it3BatteryLock = false, it3EStop = false;
bool it3TofSampled[2]{};
uint8_t it3TofPollingMask = 0, it3TofRawStatus[2]{};
bool it3TofAlternating = false;
uint8_t it3TofActiveSide = 0;
uint32_t it3TofShotAt = 0;
VL53L1X::RangeStatus it3TofStatus[2] = {VL53L1X::None, VL53L1X::None};
uint16_t it3TofRawMm[2]{};
uint32_t it3TofSamples[2]{};
bool it3ButtonWasDown = true, it3BelowThreshold = false;
uint8_t it3BatteryCount = 0, it3BatteryIndex = 0;
uint16_t it3BatterySamples[8]{}, it3TofMm[2]{};
uint32_t it3BatterySum = 0, it3BatteryAt = 0, it3BelowAt = 0, it3TofPollAt = 0;
uint32_t it3TofFreshAt[2]{}, it3BootTick = 0, it3BootPrescale = 0;
bool it3BootWatchdog = false, it3BootCrystal = false;
volatile bool it3IrPending[2]{};
volatile uint32_t it3IrAt[2]{};
volatile uint32_t it3IrEdges[2]{};
volatile bool it3IrCutPwm[2]{};
volatile uint32_t it3IrCutDelayUs[2]{};
bool it3IrMonitor = false;
// 2026-12-07 IR glitch filter. Driving tests showed single-edge false E_STOPs at motor start with the arena empty,
// and with the module unplugged on the old wiring; a real box at 8 cm holds D51 steadily LOW. E_STOP needs D51 LOW
// for IT3_IR_CONFIRM_US, or a burst of IT3_IR_BURST_EDGES falling edges within IT3_IR_BURST_US (chattering target).
constexpr uint32_t IT3_IR_CONFIRM_US = 5000;
constexpr uint32_t IT3_IR_BURST_EDGES = 16;   // IT5 2026-12-09 (Amin, firmware only): was 8. Dry run 2 had 4 false
// "edge burst" E_STOPs during push-outs/U-turns (motor noise on D51; the 10k pull-up is not fitted). A real box at
// 8-10 cm chattered 500-1200 edges/s (10-24 per 20 ms, 2026-12-06); a steady box at <= 8 cm uses the 5 ms LOW path.
constexpr uint32_t IT3_IR_BURST_US = 20000;
bool it3IrLowActive[2]{};
uint32_t it3IrLowSince[2]{}, it3IrGlitches[2]{}, it3IrBurstAt[2]{}, it3IrBurstEdges[2]{};
uint32_t it3IrMonitorAt = 0, it3IrMonitorSeen[2]{};
float it3PackV = 0.0f, it3MotionMinV = 0.0f;
// IT5 2026-12-09 20:1x: R17 cut-off as a variable. 6.6 V at every boot (compliant). B <V> lowers it for TEST-ONLY runs
// on partly charged packs (Amin's request); runs started below 6.6 V are logged as not R17-compliant.
float it3LowBattV = 5.8f;   // 2026-12-10 01:46 DEMO DECISION (operator): weak AA packs sag to ~6.0 V; 5.8 V default, NOT R17 (6.6 V). "B 6.6" restores R17.

uint32_t it3ReadRtt() {
  uint32_t a, b = RTT->RTT_VR;
  do { a = b; b = RTT->RTT_VR; } while (a != b);
  return b;
}

bool it3CrystalReady() { return (SUPC->SUPC_SR & SUPC_SR_OSCSEL) != 0; }

void watchdogSetup() {
  // Preserve the timebase established before a deliberate stall.
  it3BootTick = it3ReadRtt();
  it3BootPrescale = RTT->RTT_MR & RTT_MR_RTPRES_Msk;
  it3BootCrystal = it3CrystalReady();
  it3BootWatchdog =
      ((RSTC->RSTC_SR & RSTC_SR_RSTTYP_Msk) >> RSTC_SR_RSTTYP_Pos) == 2;
  watchdogEnable(250);
}

void it3ReportReset() {
  if (GPBR->SYS_GPBR[7] != IT3_WATCHDOG_MARKER) return;
  GPBR->SYS_GPBR[7] = 0;
  const uint32_t ticks = it3BootTick - GPBR->SYS_GPBR[4];
  if (!it3BootWatchdog || !it3BootCrystal || it3BootPrescale != IT3_RTT_PRESCALER ||
      ticks == 0 || ticks > IT3_RTT_HZ) {
    Serial.println("Watchdog timing unverified.");
    return;
  }
  const uint32_t upperUs = ((ticks + 1) * 1000000UL + IT3_RTT_HZ - 1) / IT3_RTT_HZ + 1000;
  Serial.print("WATCHDOG | last refresh to early boot <= ");
  Serial.print(upperUs);
  Serial.println(" us | FAULT | motor PWM commanded off; verify D6/D7 on trace");
}

void it3ForceWatchdog() {
  if (!it3CrystalReady()) {
    SUPC->SUPC_CR = SUPC_CR_KEY(0xA5) | SUPC_CR_XTALSEL_CRYSTAL_SEL;
    const uint32_t startedAt = millis();
    while (!it3CrystalReady() && millis() - startedAt < 5000) watchdogReset();
  }
  if (!it3CrystalReady()) {
    Serial.println("Watchdog test canceled: retained clock unavailable.");
    return;
  }
  RTT->RTT_MR = RTT_MR_RTPRES(IT3_RTT_PRESCALER) | RTT_MR_RTTRST;
  Serial.println("Inducing one watchdog stall.");
  Serial.flush();
  noInterrupts();
  GPBR->SYS_GPBR[4] = it3ReadRtt();
  GPBR->SYS_GPBR[7] = IT3_WATCHDOG_MARKER;
  watchdogReset();
  while (true) {}
}

void it3IrEdge(uint8_t side) {
  ++it3IrEdges[side];
  if (it3IrPending[side]) return;
  // 2026-12-07: no immediate PWM cut here. A single edge can be a motor-start glitch;
  // it3PollSafety() confirms the input stays LOW for IT3_IR_CONFIRM_US before E_STOP.
  const uint32_t edgeUs = micros();
  it3IrAt[side] = edgeUs;
  it3IrPending[side] = true;
}
void it3IrLeftEdge() { it3IrEdge(0); }
void it3IrRightEdge() { it3IrEdge(1); }

void it3ToggleIrMonitor() {
  it3IrMonitor = !it3IrMonitor;
  it3IrMonitorSeen[0] = it3IrEdges[0];
  it3IrMonitorSeen[1] = it3IrEdges[1];
  Serial.println(it3IrMonitor ? "IR monitor ON | each HIGH-to-LOW edge is counted | I turns it off" :
                              "IR monitor OFF");
}

void it3ReportIrEdges(uint32_t now) {
  if (!it3IrMonitor || now - it3IrMonitorAt < 200) return;
  const uint32_t left = it3IrEdges[0], right = it3IrEdges[1];
  if (left == it3IrMonitorSeen[0] && right == it3IrMonitorSeen[1]) return;
  Serial.print("IR falling edges | left +");
  Serial.print(left - it3IrMonitorSeen[0]);
  Serial.print(" | right +");
  Serial.println(right - it3IrMonitorSeen[1]);
  it3IrMonitorSeen[0] = left;
  it3IrMonitorSeen[1] = right;
  it3IrMonitorAt = now;
}

void it3SetupInputs() {
  // setup() writes zero duty before this call, which enables the PWM clock.
  PWM->PWM_OOV &= ~IT3_MOTOR_PWM_OVERRIDE;
  PWM->PWM_OSS = IT3_MOTOR_PWM_OVERRIDE;
  it3BatteryLock = GPBR->SYS_GPBR[3] == IT3_BATTERY_LOCK_MARKER;
  for (const uint8_t pin : IT3_IR) pinMode(pin, INPUT_PULLUP);
  pinMode(IT3_START, INPUT_PULLUP);
  analogReadResolution(12);
  attachInterrupt(digitalPinToInterrupt(IT3_IR[0]), it3IrLeftEdge, FALLING);
  attachInterrupt(digitalPinToInterrupt(IT3_IR[1]), it3IrRightEdge, FALLING);
}

bool it3StartTofShot(uint8_t side) {
  SoftTofWire& bus = it3TofBus[side];
  bus.clearError();
  it3Tof[side].readSingle(false);
  it3TofActiveSide = side;
  it3TofShotAt = millis();
  return !bus.hadError();
}

bool it3InitTof(bool rightOnly) {
  it3TofInitialized = false;
  it3TofPollingMask = 0;
  it3TofAlternating = !rightOnly;
  for (uint8_t i = 0; i < 2; ++i) {
    it3TofMm[i] = 0;
    it3TofBadRun[i] = 0;
    it3TofHwRun[i] = 0;
    it3TofSampled[i] = false;
    it3TofStatus[i] = VL53L1X::None;
    it3TofRawMm[i] = 0;
    it3TofSamples[i] = 0;
    it3TofRawStatus[i] = 0;
    if (rightOnly && i == 0) continue;
    watchdogReset();
    SoftTofWire& bus = it3TofBus[i];
    bus.begin();
    Serial.print(i == 0 ? "Left ToF D36/D37 | " : "Right ToF D38/D39 | ");
    // 2026-12-07: after a Due reset mid-transfer a VL53L1X can hold SDA LOW waiting for clocks. Standard I2C bus
    // clear: up to 9 SCL pulses (open drain) until SDA releases, then a STOP. Only a LOW SCL is reported as wiring.
    if (digitalRead(IT3_TOF_SDA[i]) == LOW && digitalRead(IT3_TOF_SCL[i]) == HIGH) {
      uint8_t pulses = 0;
      while (digitalRead(IT3_TOF_SDA[i]) == LOW && pulses < 9) {
        pinMode(IT3_TOF_SCL[i], OUTPUT); digitalWrite(IT3_TOF_SCL[i], LOW); delayMicroseconds(10);
        pinMode(IT3_TOF_SCL[i], INPUT); delayMicroseconds(10);
        ++pulses;
      }
      pinMode(IT3_TOF_SDA[i], OUTPUT); digitalWrite(IT3_TOF_SDA[i], LOW); delayMicroseconds(10);   // STOP
      pinMode(IT3_TOF_SDA[i], INPUT); delayMicroseconds(10);
      Serial.print("SDA was held LOW; bus clear with "); Serial.print(pulses); Serial.print(" clocks -> SDA ");
      Serial.print(digitalRead(IT3_TOF_SDA[i]) ? "released | " : "still LOW | ");
    }
    if (digitalRead(IT3_TOF_SDA[i]) == LOW || digitalRead(IT3_TOF_SCL[i]) == LOW) {
      Serial.print("Bus line LOW (SDA "); Serial.print(digitalRead(IT3_TOF_SDA[i]));
      Serial.print(" SCL "); Serial.print(digitalRead(IT3_TOF_SCL[i]));
      Serial.println("). Check power, ground and pull-ups.");
      continue;
    }
    bus.beginTransmission(0x29);
    if (bus.endTransmission() != 0) {
      Serial.println("No response at default address 0x29.");
      continue;
    }
    it3Tof[i] = VL53L1X();
    it3Tof[i].setBus(&bus);
    it3Tof[i].setTimeout(45);
    bus.clearError();
    if (!it3Tof[i].init()) {
      Serial.println("Device acknowledged 0x29 but VL53L1X initialization failed.");
      continue;
    }
    // The library allows a temporary NACK while the sensor is in software reset.
    bus.clearError();
    if (!it3Tof[i].setDistanceMode(VL53L1X::Short) ||
        !it3Tof[i].setMeasurementTimingBudget(rightOnly ? IT3_TOF_BUDGET_US : IT3_TOF_ALTERNATING_BUDGET_US)) {
      Serial.println("Range configuration failed.");
      continue;
    }
    if (rightOnly) it3Tof[i].startContinuous(IT3_TOF_PERIOD_MS);
    if (bus.hadError()) {
      Serial.println("I2C error during range configuration.");
      continue;
    }
    it3TofPollingMask |= 1u << i;
    Serial.println(rightOnly ? "Ready at 0x29. Short mode, 33 ms budget / 50 ms period." :
                               "Ready at 0x29. Alternating single shots, 20 ms budget.");
  }
  it3TofFreshAt[0] = it3TofFreshAt[1] = millis();
  if (it3TofAlternating && it3TofPollingMask &&
      !it3StartTofShot(it3TofPollingMask & 1 ? 0 : 1)) {
    it3TofPollingMask = 0;
    Serial.println("Could not start first ToF single shot.");
  }
  it3TofInitialized = it3TofPollingMask == 3;
  return rightOnly ? it3TofPollingMask == 2 : it3TofInitialized;
}

void it3Halt(const char* reason, uint32_t detectedUs, bool obstacle) {
  stopMotors();
  const uint32_t elapsedUs = micros() - detectedUs;
  it3Enabled = false;
  it3EStop = obstacle;
  // IT5 2026-12-09 (Amin's request): a ToF sensor fault during a run stops the motors and re-initializes the ToF
  // (what a reset did on the robot) instead of ending the run. Re-init failing 3 times, or a 6th fault, is a FAULT.
  const bool tofFault = !obstacle && strstr(reason, "ToF") != nullptr;
  const bool runEStop = obstacle ? it5HandleEStop(reason) : (tofFault && it5HandleTofFault(reason));
  if (!runEStop) enterFault(reason);
  Serial.print(obstacle ? "E_STOP" : (runEStop ? "ToF RECOVERY (motors stopped)" : "FAULT"));
  Serial.print(" | ");
  Serial.print(reason);
  Serial.print(" | detection to PWM-off command ");
  Serial.print(elapsedUs);
  Serial.println(" us | physical stop requires external evidence");
}

bool it3PollSafety(bool moving) {
  const uint32_t now = millis();
  bool irPending[2], irCutPwm[2];
  uint32_t irAt[2], irCutDelayUs[2];
  noInterrupts();
  for (uint8_t i = 0; i < 2; ++i) {
    irPending[i] = it3IrPending[i];
    irAt[i] = it3IrAt[i];
    irCutPwm[i] = it3IrCutPwm[i];
    irCutDelayUs[i] = it3IrCutDelayUs[i];
    it3IrPending[i] = false;
    it3IrCutPwm[i] = false;
  }
  interrupts();
  (void)irCutPwm; (void)irCutDelayUs;
  if (moving || it3Enabled) {
    const uint32_t sampledUs = micros();
    for (uint8_t i = 0; i < 2; ++i) {
      const bool lowNow = digitalRead(IT3_IR[i]) == LOW;
      const char* name = i == 0 ? "Left" : "Right";
      // Burst fallback: many edges in a short window means a real, flickering target.
      noInterrupts();
      const uint32_t edges = it3IrEdges[i];
      interrupts();
      if (sampledUs - it3IrBurstAt[i] > IT3_IR_BURST_US) {
        it3IrBurstAt[i] = sampledUs;
        it3IrBurstEdges[i] = edges;
      } else if (edges - it3IrBurstEdges[i] >= IT3_IR_BURST_EDGES) {
        PWM->PWM_OSS = IT3_MOTOR_PWM_OVERRIDE;
        Serial.print("IR burst | "); Serial.print(edges - it3IrBurstEdges[i]);
        Serial.print(" falling edges in "); Serial.print(sampledUs - it3IrBurstAt[i]); Serial.println(" us");
        it3Halt(i == 0 ? "Left IR obstacle (edge burst)" : "Right IR obstacle (edge burst)",
                it3IrLowActive[i] ? it3IrLowSince[i] : it3IrBurstAt[i], true);
        it3IrLowActive[i] = false;
        return false;
      }
      if (!it3IrLowActive[i] && (irPending[i] || lowNow)) {
        it3IrLowActive[i] = true;
        it3IrLowSince[i] = irPending[i] ? irAt[i] : sampledUs;
      }
      if (!it3IrLowActive[i]) continue;
      const uint32_t lowUs = sampledUs - it3IrLowSince[i];
      if (lowNow && lowUs >= IT3_IR_CONFIRM_US) {
        PWM->PWM_OSS = IT3_MOTOR_PWM_OVERRIDE;
        it3IrLowActive[i] = false;
        it3Halt(i == 0 ? "Left IR obstacle" : "Right IR obstacle", it3IrLowSince[i], true);
        Serial.print("IR confirmed LOW for ");
        Serial.print(lowUs);
        Serial.print(" us (filter ");
        Serial.print(IT3_IR_CONFIRM_US);
        Serial.println(" us) | detection time above is from the first falling edge");
        return false;
      }
      if (!lowNow) {
        ++it3IrGlitches[i];
        it3IrLowActive[i] = false;
        // IT5: one summary line per second at most. The first IT5 run printed 86 lines in 30 s (motor noise on D51),
        // and every line blocks the loop while the serial buffer drains.
        static uint32_t glitchPrintMs[2]{}, glitchPrinted[2]{};
        if (now - glitchPrintMs[i] >= 1000) {
          Serial.print("IR glitches ignored | ");
          Serial.print(name);
          Serial.print(" | +"); Serial.print(it3IrGlitches[i] - glitchPrinted[i]);
          Serial.print(" since last report, last back HIGH within ");
          Serial.print(lowUs);
          Serial.print(" us | total this boot ");
          Serial.println(it3IrGlitches[i]);
          glitchPrintMs[i] = now;
          glitchPrinted[i] = it3IrGlitches[i];
        }
      }
    }
  } else {
    it3IrLowActive[0] = it3IrLowActive[1] = false;
    it3ReportIrEdges(now);
  }

  if (now - it3BatteryAt >= 125) {
    it3BatteryAt = now;
    const uint16_t sample = analogRead(IT3_BATTERY);
    it3BatterySum -= it3BatterySamples[it3BatteryIndex];
    it3BatterySamples[it3BatteryIndex] = sample;
    it3BatterySum += sample;
    it3BatteryIndex = (it3BatteryIndex + 1) % 8;
    if (it3BatteryCount < 8) ++it3BatteryCount;
    it3PackV = it3BatterySum * (3.3f * IT3_PACK_SCALE / 4095.0f) / it3BatteryCount;
    if (moving && it3PackV < it3MotionMinV) it3MotionMinV = it3PackV;
    const bool below = it3BatteryCount == 8 && it3PackV < it3LowBattV;
    if (below && !it3BelowThreshold) it3BelowAt = now;
    it3BelowThreshold = below;
    if (it3Enabled && below && now - it3BelowAt >= 2000) {
      it3BatteryLock = true;
      GPBR->SYS_GPBR[3] = IT3_BATTERY_LOCK_MARKER;
      it3Halt(it3LowBattV < 6.6f ? "Battery below TEST-ONLY limit for 2 s" : "Battery below 6.6 V for 2 s", micros(), false);
      return false;
    }
  }

  const bool buttonDown = digitalRead(IT3_START) == LOW;
  if (it3BatteryLock && !moving && !it3ButtonWasDown && buttonDown &&
      it3BatteryCount == 8 && it3PackV >= 6.7f) {
    it3BatteryLock = false;
    GPBR->SYS_GPBR[3] = 0;
    Serial.println("Battery restart threshold and start-button press confirmed. Send c.");
  }
  it3ButtonWasDown = buttonDown;

  if (!it3TofPollingMask || now - it3TofPollAt < 5) return true;
  it3TofPollAt = now;
  for (uint8_t i = 0; i < 2; ++i) {
    if (moving && (it3TofPollingMask & (1u << i)) && now - it3TofFreshAt[i] >= IT3_TOF_STALE_MS) {
      it3TofInitialized = false;
      it3TofPollingMask = 0;
      it3Halt(i == 0 ? "Left ToF data stale" : "Right ToF data stale", micros(), false);
      return false;
    }
  }
  for (uint8_t i = 0; i < 2; ++i) {
    if (!(it3TofPollingMask & (1u << i))) continue;
    if (it3TofAlternating && i != it3TofActiveSide) continue;
    SoftTofWire& bus = it3TofBus[i];
    bus.clearError();
    const bool ready = it3Tof[i].dataReady();
    const bool statusReadFailed = bus.hadError();
    bool badHw = false;
    if (ready && !bus.hadError()) {
      const uint16_t mm = it3Tof[i].read(false);
      // 2026-12-09 23:5x: raw status 3 (NOVHVVALUEFOUND, mapped to HardwareFail) now arrives on BOTH ToFs at rest,
      // mixed with good samples, and kept every run in FAULT. It is treated as 'no reading this sample'; only a run
      // of IT3_TOF_HW_RUN_LIMIT consecutive status-3 samples (~1 s) is a hardware FAULT. Silent sensors are still
      // caught by the stale limit (R16).
      const bool hwStatus = it3Tof[i].ranging_data.range_status == VL53L1X::HardwareFail;
      const bool corrupt = !bus.hadError() && !hwStatus && mm > IT3_TOF_MAX_SANE_MM &&
          it3TofBadRun[i] + 1 < IT3_TOF_BAD_LIMIT;
      if (!bus.hadError() && !corrupt) {
        it3TofBadRun[i] = 0;
        it3TofFreshAt[i] = now;
        it3TofSampled[i] = true;
        ++it3TofSamples[i];
        it3TofRawMm[i] = mm;
        it3TofRawStatus[i] = it3Tof[i].rawRangeStatus();
        it3TofStatus[i] = it3Tof[i].ranging_data.range_status;
        const bool valid = it3TofStatus[i] == VL53L1X::RangeValid ||
                           it3TofStatus[i] == VL53L1X::RangeValidNoWrapCheckFail;
        it3TofMm[i] = valid ? mm : 0;
        if (hwStatus) {
          ++it3TofHwRun[i]; ++it3TofHwTotal[i];
          if (it3TofHwTotal[i] % 25 == 1) {
            Serial.print(i == 0 ? "ToF status 3 treated as no reading | Left" : "ToF status 3 treated as no reading | Right");
            Serial.print(" | total "); Serial.print(it3TofHwTotal[i]); Serial.print(" | in a row "); Serial.println(it3TofHwRun[i]);
          }
        } else {
          it3TofHwRun[i] = 0;
        }
        if (hwStatus && it3TofHwRun[i] >= IT3_TOF_HW_RUN_LIMIT) {
          it3TofInitialized = false;
          it3TofPollingMask = 0;
          it3Halt(i == 0 ? "Left ToF hardware fault" : "Right ToF hardware fault", micros(), false);
          Serial.print("ToF raw sensor status ");
          Serial.print(it3TofRawStatus[i]);
          Serial.print(" | raw distance ");
          Serial.print(it3TofRawMm[i]);
          Serial.println(" mm");
          return false;
        }
      }
      badHw = corrupt;
    }
    if ((bus.hadError() || badHw) && ++it3TofBadRun[i] < IT3_TOF_BAD_LIMIT) {
      ++it3TofGlitchCount[i];
      Serial.print(i == 0 ? "ToF glitch ignored | Left" : "ToF glitch ignored | Right");
      Serial.print(badHw ? " | bad sample status " : " | I2C error");
      if (badHw) { Serial.print(it3Tof[i].rawRangeStatus()); Serial.print(" raw "); Serial.print(it3Tof[i].ranging_data.range_mm); }
      Serial.print(" | glitches this boot "); Serial.println(it3TofGlitchCount[i]);
      bus.clearError();
      if (it3TofAlternating) {
        if (!it3StartTofShot(i)) {   // retry the same side once
          it3TofInitialized = false;
          it3TofPollingMask = 0;
          it3Halt(i == 0 ? "Left ToF single shot failed to start" : "Right ToF single shot failed to start", micros(), false);
          return false;
        }
        break;
      }
      continue;
    }
    const bool timedOut = it3TofAlternating ? !ready && now - it3TofShotAt >= IT3_TOF_SHOT_TIMEOUT_MS :
                                                now - it3TofFreshAt[i] >= IT3_TOF_STALE_MS;
    if (bus.hadError() || timedOut) {
      it3TofInitialized = false;
      it3TofPollingMask = 0;
      const bool left = i == 0;
      const char* reason;
      if (statusReadFailed) {
        reason = left ? "Left ToF I2C error reading ready status" : "Right ToF I2C error reading ready status";
      } else if (bus.hadError()) {
        reason = left ? "Left ToF I2C error reading range" : "Right ToF I2C error reading range";
      } else {
        reason = left ? "Left ToF sample timeout" : "Right ToF sample timeout";
      }
      it3Halt(reason, micros(), false);
      return false;
    }
    if (moving && it3TofMm[i] && it3TofMm[i] <= 80) {
      // IT5: keep ranging through E_STOP (T13 needs fresh readings); IT4 returned before the next shot.
      if (it3TofAlternating && ready) it3StartTofShot(it3TofPollingMask == 3 ? 1 - i : i);
      it3Halt(i == 0 ? "Left ToF obstacle <= 80 mm" : "Right ToF obstacle <= 80 mm", micros(), true);
      return false;
    }
    if (it3TofAlternating) {
      const uint8_t next = it3TofPollingMask == 3 ? 1 - i : i;
      if (ready && !it3StartTofShot(next)) {
        it3TofInitialized = false;
        it3TofPollingMask = 0;
        it3Halt(next == 0 ? "Left ToF single shot failed to start" : "Right ToF single shot failed to start",
                micros(), false);
        return false;
      }
      break;
    }
  }
  return true;
}

bool it3SafetyInputsReady() {
  return it3TofInitialized && !it3BatteryLock &&
         it3TofSampled[0] && it3TofSampled[1] &&
         it3BatteryCount == 8 && it3PackV >= it3LowBattV + 0.1f &&
         digitalRead(IT3_IR[0]) == HIGH && digitalRead(IT3_IR[1]) == HIGH &&
         (!it3TofMm[0] || it3TofMm[0] > 80) && (!it3TofMm[1] || it3TofMm[1] > 80);
}

bool it3MotionReady() { return it3Enabled && it3SafetyInputsReady(); }

bool it3ArmMotion() {
  if (!it3SafetyInputsReady()) return false;
  noInterrupts();
  const bool irClear = !it3IrPending[0] && !it3IrPending[1] &&
                       digitalRead(IT3_IR[0]) == HIGH && digitalRead(IT3_IR[1]) == HIGH;
  if (irClear) {
    PWM->PWM_OSC = IT3_MOTOR_PWM_OVERRIDE;
    it3Enabled = true;
  }
  interrupts();
  return irClear;
}

void it3PrintSafety() {
  Serial.print("IT3 | IR L/R ");
  Serial.print(digitalRead(IT3_IR[0])); Serial.print('/');
  Serial.print(digitalRead(IT3_IR[1]));
  Serial.print(" | ToF L/R mm (0=no valid target) ");
  Serial.print(it3TofMm[0]); Serial.print('/'); Serial.print(it3TofMm[1]);
  Serial.print(it3TofInitialized ? " | ToF online" :
               it3TofPollingMask ? " | single ToF online (motors blocked)" : " | ToF offline");
  Serial.print(" | battery average "); Serial.print(it3PackV, 3);
  Serial.print(" V | samples "); Serial.print(it3BatteryCount);
  Serial.print(" | min during last motion "); Serial.print(it3MotionMinV, 3);
  Serial.print(" V | ");
  Serial.println(it3BatteryLock ? "battery restart locked" : it3EStop ? "E_STOP latched" :
                 it3Enabled ? "armed" : "disarmed");
  Serial.print("IR falling edges since boot | left ");
  Serial.print(it3IrEdges[0]);
  Serial.print(" | right ");
  Serial.println(it3IrEdges[1]);
  for (uint8_t i = 0; i < 2; ++i) {
    Serial.print(i == 0 ? "ToF left" : "ToF right");
    Serial.print(" | samples "); Serial.print(it3TofSamples[i]);
    if (!it3TofSampled[i]) {
      Serial.println(" | no completed sample");
      continue;
    }
    Serial.print(" | age "); Serial.print(millis() - it3TofFreshAt[i]);
    Serial.print(" ms | "); Serial.print(VL53L1X::rangeStatusToString(it3TofStatus[i]));
    Serial.print(" | sensor status "); Serial.print(it3TofRawStatus[i]);
    Serial.print(" | raw "); Serial.print(it3TofRawMm[i]);
    Serial.println(" mm");
  }
}
