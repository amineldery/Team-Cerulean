// SYSC 4805 Team Cerulean - UT2: IMU handler, MinIMU-9 v5 (owner M1)
// Board: Arduino Due (Programming Port). Serial Monitor 115200, line ending "Newline".
// Requirement: R11. Pass (Table 9): drift at most 1 deg in 60 s after bias correction;
// 90 +- 2 deg on 10 of 10 protractor rotations; I2C error code within 50 ms of unplugging.
//
// Wiring: IMU SDA -> D20, SCL -> D21, VIN -> 3.3 V, GND -> GND (LSM6DS33 at 0x6B or 0x6A).
//
// Commands:
//   a        collect a 30 s stationary baseline, then measure drift for 60 s
//   c        stationary bench calibration only (30 s)
//   d        60 s drift test (robot still): prints yaw drift and PASS/FAIL
//   z        zero yaw before a protractor rotation
//   r        record the yaw after rotating the robot 90 deg on the protractor board (10 times)
//   y        toggle a live yaw stream (5 Hz)
//   ?        help
// Unplug test: while running, pull the IMU SDA or VIN wire. The sketch prints the time from the
// last good reading to the IMU_ERR_I2C status. It re-initialises by itself when plugged back in.
//
// Non-blocking: the handler is sampled at 100 Hz from loop(); no delay() in loop().

#include <Wire.h>

const uint32_t SAMPLE_US = 10000;          // 100 Hz
const float GYRO_DPS_PER_LSB = 0.00875f;   // +-245 dps
const float TEMP_LSB_PER_C = 16.0f;
const int YAW_SIGN = 1;                    // set -1 if a CCW rotation reads negative
const uint32_t STARTUP_CAL_MS = 2000, BENCH_CAL_MS = 30000;
const uint32_t DRIFT_MS = 60000UL, REINIT_MS = 500;

enum ImuStatus : uint8_t { IMU_OK, IMU_NOT_READY, IMU_CALIBRATING, IMU_ERR_I2C, IMU_ERR_ID };
const char* imuStatusName(ImuStatus s) {
  switch (s) { case IMU_OK: return "IMU_OK"; case IMU_NOT_READY: return "IMU_NOT_READY";
               case IMU_CALIBRATING: return "IMU_CALIBRATING"; case IMU_ERR_I2C: return "IMU_ERR_I2C";
               default: return "IMU_ERR_ID"; }
}

// ---------------- low-level I2C ----------------
uint8_t imuAddr = 0x6B;
bool regWrite(uint8_t r, uint8_t v) { Wire.beginTransmission(imuAddr); Wire.write(r); Wire.write(v); return Wire.endTransmission() == 0; }
bool regRead(uint8_t r, uint8_t* b, uint8_t n) {
  Wire.beginTransmission(imuAddr); Wire.write(r);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(imuAddr, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) b[i] = Wire.read();
  return true;
}

// ---------------- IMU handler ----------------
ImuStatus imuStatus = IMU_NOT_READY;
float biasZ = 0, yawDeg = 0, rateZ = 0;
int16_t gyroTemperatureRaw = 0;
uint32_t lastSampleUs = 0, lastGoodMs = 0, lastInitMs = 0, calStartMs = 0;
uint32_t calDurationMs = STARTUP_CAL_MS;
double calWeightedRate = 0;
uint32_t calSampleTimeUs = 0;

ImuStatus imuInit() {
  lastInitMs = millis();
  const uint8_t addrs[2] = {0x6B, 0x6A};
  for (uint8_t a : addrs) {
    imuAddr = a;
    uint8_t who;
    if (regRead(0x0F, &who, 1)) {
      if (who != 0x69) return IMU_ERR_ID;
      if (!regWrite(0x12, 0x44) ||  // CTRL3_C: block data update and auto-increment
          !regWrite(0x10, 0x80) ||  // CTRL1_XL: 1.66 kHz, +-2 g
          !regWrite(0x11, 0x40)) {  // CTRL2_G: 104 Hz, 245 dps
        return IMU_ERR_I2C;
      }
      lastGoodMs = millis();
      return IMU_OK;
    }
  }
  return IMU_ERR_I2C;
}

void imuStartCalibration(uint32_t durationMs) {
  calWeightedRate = 0;
  calSampleTimeUs = 0;
  calStartMs = millis();
  calDurationMs = durationMs;
  imuStatus = IMU_CALIBRATING;
  Serial.print(F("calibrating: keep still "));
  Serial.print(durationMs / 1000);
  Serial.println(F(" s"));
}

// Call every loop. Returns the current status; does work only at 100 Hz.
ImuStatus imuUpdate() {
  uint32_t nowUs = micros();
  const uint32_t sampleIntervalUs = nowUs - lastSampleUs;
  if (sampleIntervalUs < SAMPLE_US) return imuStatus;
  lastSampleUs = nowUs;

  if (imuStatus == IMU_ERR_I2C || imuStatus == IMU_ERR_ID || imuStatus == IMU_NOT_READY) {
    if (millis() - lastInitMs >= REINIT_MS) {
      ImuStatus s = imuInit();
      if (s == IMU_OK) {
        Serial.println(F("IMU reconnected"));
        imuStartCalibration(STARTUP_CAL_MS);
      }
      else imuStatus = s;
    }
    return imuStatus;
  }

  uint8_t b[8];
  if (!regRead(0x20, b, sizeof(b))) {  // Read temperature and the complete X/Y/Z gyro sample.
    imuStatus = IMU_ERR_I2C;
    const uint32_t timeSinceLastReadMs = millis() - lastGoodMs;
    Serial.print(F("IMU_ERR_I2C reported ")); Serial.print(timeSinceLastReadMs);
    Serial.print(F(" ms after the last good reading  "));
    Serial.println(timeSinceLastReadMs <= 50 ? F("PASS (<= 50 ms)") : F("FAIL"));
    return imuStatus;
  }
  lastGoodMs = millis();
  gyroTemperatureRaw = static_cast<int16_t>(b[0] | (b[1] << 8));
  const float raw = static_cast<int16_t>(b[6] | (b[7] << 8)) * GYRO_DPS_PER_LSB;

  if (imuStatus == IMU_CALIBRATING) {
    calWeightedRate += static_cast<double>(raw) * sampleIntervalUs;
    calSampleTimeUs += sampleIntervalUs;
    if (millis() - calStartMs >= calDurationMs) {
      biasZ = calWeightedRate / calSampleTimeUs;
      yawDeg = 0;
      imuStatus = IMU_OK;
      Serial.print(F("bias z = ")); Serial.print(biasZ, 4); Serial.println(F(" dps"));
    }
    return imuStatus;
  }
  rateZ = YAW_SIGN * (raw - biasZ);
  yawDeg += rateZ * (sampleIntervalUs * 1e-6f);
  return imuStatus;
}

// ---------------- tests ----------------
enum class DriftStage : uint8_t { Idle, Calibrating, Measuring };
DriftStage driftStage = DriftStage::Idle;
bool stream = false;
uint32_t driftStartMs = 0, lastStreamMs = 0;
float driftStartYaw = 0;
int16_t driftStartTemperatureRaw = 0;
int rotN = 0, rotPass = 0;
float rotMin = 999, rotMax = -999;

void help() {
  Serial.println(F("a calibrate + drift | c calibration only | d drift only"));
  Serial.println(F("z zero yaw | r record 90 deg | y stream | ? help"));
}

void startDriftMeasurement() {
  driftStage = DriftStage::Measuring;
  driftStartMs = millis();
  driftStartYaw = yawDeg;
  driftStartTemperatureRaw = gyroTemperatureRaw;
  Serial.println(F("drift test: keep the robot still for 60 s"));
}

void serviceDriftTest() {
  if (driftStage == DriftStage::Idle) return;
  if (imuStatus == IMU_CALIBRATING && driftStage == DriftStage::Calibrating) return;
  if (imuStatus != IMU_OK) {
    driftStage = DriftStage::Idle;
    Serial.println(F("drift test stopped: IMU not OK"));
    return;
  }
  if (driftStage == DriftStage::Calibrating) {
    startDriftMeasurement();
    return;
  }
  if (millis() - driftStartMs < DRIFT_MS) return;

  driftStage = DriftStage::Idle;
  const float signedDrift = yawDeg - driftStartYaw;
  const float drift = fabs(signedDrift);
  const float temperatureChangeC = (gyroTemperatureRaw - driftStartTemperatureRaw) / TEMP_LSB_PER_C;
  Serial.print(F("drift in 60 s: ")); Serial.print(drift, 2); Serial.print(F(" deg  "));
  Serial.println(drift <= 1.0f ? F("PASS (<= 1 deg)") : F("FAIL"));
  Serial.print(F("signed drift: ")); Serial.print(signedDrift, 3);
  Serial.print(F(" deg | gyro temperature change: ")); Serial.print(temperatureChangeC, 2);
  Serial.println(F(" C"));
}

void handleLine(String cmd) {
  cmd.trim(); if (!cmd.length()) return;
  if (cmd[0] != 'y' && cmd[0] != '?') {
    if (driftStage != DriftStage::Idle) {
      Serial.println(F("Wait for the drift test to finish."));
      return;
    }
    if (imuStatus != IMU_OK) {
      Serial.println(imuStatusName(imuStatus));
      return;
    }
  }
  switch (cmd[0]) {
    case 'a':
      driftStage = DriftStage::Calibrating;
      imuStartCalibration(BENCH_CAL_MS);
      break;
    case 'c':
      imuStartCalibration(BENCH_CAL_MS);
      break;
    case 'd':
      startDriftMeasurement();
      break;
    case 'z': yawDeg = 0; Serial.println(F("yaw zeroed: rotate 90 deg, then 'r'")); break;
    case 'r': {
      float a = fabs(yawDeg);
      rotN++; bool ok = a >= 88.0f && a <= 92.0f; if (ok) rotPass++;
      rotMin = min(rotMin, a); rotMax = max(rotMax, a);
      Serial.print(F("rotation ")); Serial.print(rotN); Serial.print(F(": ")); Serial.print(a, 2);
      Serial.print(F(" deg  ")); Serial.print(ok ? F("PASS") : F("FAIL"));
      Serial.print(F("   (")); Serial.print(rotPass); Serial.print(F(" of ")); Serial.print(rotN);
      Serial.print(F(" in 88-92, range ")); Serial.print(rotMin, 1); Serial.print(F(" to ")); Serial.print(rotMax, 1); Serial.println(F(")"));
      break;
    }
    case 'y': stream = !stream; break;
    case '?': help(); break;
    default: Serial.println(F("unknown command, ? for help"));
  }
}

String line;
void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis(); while (!Serial && millis() - t0 < 2000) {}
  Wire.begin(); Wire.setClock(400000);
  Serial.println(F("\nUT2 IMU test (M1), 30 s baseline"));
  imuStatus = imuInit();
  Serial.print(F("init: ")); Serial.println(imuStatusName(imuStatus));
  if (imuStatus == IMU_OK) imuStartCalibration(STARTUP_CAL_MS);
  help();
}

void loop() {
  imuUpdate();
  serviceDriftTest();
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { handleLine(line); line = ""; } else line += ch;
  }
  uint32_t now = millis();
  if (stream && now - lastStreamMs >= 200) {
    lastStreamMs = now;
    Serial.print(F("yaw ")); Serial.print(yawDeg, 2); Serial.print(F(" deg  rate ")); Serial.print(rateZ, 2);
    Serial.print(F(" dps  ")); Serial.println(imuStatusName(imuStatus));
  }
}
