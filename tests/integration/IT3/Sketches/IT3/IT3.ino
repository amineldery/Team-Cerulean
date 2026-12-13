// SYSC 4805 Team Cerulean - IT3 integrated safety test, based on IT2.
// Due: motors DIR D4/D5, PWM D6/D7; IMU SDA D20/SCL D21.
// Line outputs: right OUT1/2/3 to D24/25/26; left OUT1/2/3 to D27/28/29.
// Bench sensor rule: LOW over close white paper and HIGH over dark tape or open space.
// The push and retreat are timed using calibrated motor commands.
// Ruler measurements and cube counts are required for the physical results.
// Changed 2026-12-03 after the first dry run: the sensors may roll past the tape while braking (was a fault),
// x = practice push that is not counted. The retreat ignores the line sensors: it reverses for r ms at power v with
// IMU heading hold. f = push time. All are locked once counted trials start.
#include <Arduino.h>
#include <math.h>
#include <stdio.h>

// --- Verified Robot Pin Assignments (Table 15) ---
const int LEFT_PWM_PIN  = 6;
const int LEFT_DIR_PIN  = 4;   // HIGH = forward
const int RIGHT_PWM_PIN = 7;
const int RIGHT_DIR_PIN = 5;   // HIGH = forward

static_assert(SDA == 20 && SCL == 21, "IT1 uses the Arduino Due D20/D21 I2C pins.");

// --- LSM6DS33 Register Map (MinIMU-9 v5 on software I2C) ---
const uint32_t I2C_HALF_PERIOD_US = 10;
const uint32_t I2C_CLOCK_RELEASE_US = 100;
const uint8_t  LSM6_ADDR_HIGH   = 0x6B;  // Pololu default (SA0 pulled high)
const uint8_t  LSM6_ADDR_LOW    = 0x6A;
const uint8_t  REG_WHO_AM_I     = 0x0F;  // Expected value: 0x69
const uint8_t  REG_CTRL1_XL     = 0x10;
const uint8_t  REG_CTRL2_G      = 0x11;
const uint8_t  REG_CTRL3_C      = 0x12;
const uint8_t  REG_STATUS       = 0x1E;
const uint8_t  REG_OUTX_L_G     = 0x22;
const uint8_t  CTRL3_CONFIG    = 0x44; // Block data update and register auto-increment
const uint8_t  SAMPLE_CONFIG   = 0x40; // 104 Hz, +/-2 g and +/-245 deg/s
const float    GYRO_DPS_PER_LSB = 0.00875f;
const float    ACCEL_G_PER_LSB  = 0.000061f;

// --- EMI Glitch Tolerance (R16: <= 100 ms to FAULT) ---
const int IMU_MAX_CONSEC_FAILS = 3;
const uint32_t IMU_MAX_GAP_US = 80000;

// --- TUNE THESE CONSTANTS DURING CALIBRATION (Command 'v' and '2') ---
// Flip to -1.0f if rotating the robot CCW (left) makes heading DECREASE
const float YAW_SIGN = 1.0f;

// Open-loop PWM limits (0-255). Calibrate with 'v' so speed is 22-24 cm/s (<=25 cm/s)
int   BASE_PWM     = 115;   // Nominal straight-line cruise PWM (~23.5 cm/s target)
int   MAX_PWM      = 128;   // PWM ceiling. Verify the physical speed cap on the floor.
int   MAX_TURN_PWM = 105;   // Nominal upper duty while the pivot is progressing.
const int PIVOT_BOOST_LIMIT_PWM = 120; // Temporary breakaway duty when heading stalls.
int   MIN_TURN_PWM = 82;    // Floor pivot duty to keep the wheels rolling near the target

// Open-loop distance timing (calibrated from 'v': ms_per_cm = 1000.0 / measured_cm_per_s)
float         MS_PER_CM      = 42.55f;
unsigned long SHIFT_EXTRA_MS = 80;    // Small ramp/inertia trim for short 20 cm shift.
const float SHIFT_DISTANCE_CORRECTION = 20.0f / 16.0f; // Baseline traveled 16 cm on the floor.

// Closed-loop IMU heading-hold PD gains (for straight legs & 20 cm shift)
float KP_HEADING = 3.2f;    // PWM per degree of heading error
float KD_HEADING = 0.18f;   // PWM per deg/s of yaw rate (damping)

// Closed-loop IMU turn parameters
const float   TURN_SLOW_ZONE_DEG = 45.0f; // Taper from maximum to minimum pivot PWM
float         TURN_TOL_DEG    = 1.5f; // Stop turning once within +/-1.5 deg (spec is +/-3 deg)
const float   TURN_SETTLE_RATE_DPS = 3.0f;
unsigned long TURN_SETTLE_MS  = 160;  // Must hold inside tolerance before advancing
const unsigned long TURN_90_TIMEOUT_MS  = 12000;
const unsigned long PIVOT_STALL_MS      = 1500;
const unsigned long PIVOT_BOOST_MS      = 250;
const int PIVOT_BOOST_PWM                = 8;
const int PIVOT_BOOST_RELEASE_PWM        = 2;  // Ease off for each degree of progress.
const float PIVOT_PROGRESS_DEG           = 1.0f;
const float PIVOT_PWM_RISE_PER_SECOND    = 150.0f; // About 0.7 s to nominal maximum duty.

// --- Timing Constants ---
const unsigned long IMU_SAMPLE_US   = 20000; // 50 Hz polling, with data-ready check
const unsigned long CAL_DURATION_MS = 10000; // Stationary bench calibration for this IT1 sketch
const unsigned long MIN_CAL_SAMPLES = 350;
const unsigned long IMU_RECOVERY_RETRY_MS = 750;
const uint8_t MAX_IMU_RECOVERY_ATTEMPTS = 3;
const uint8_t MAX_CALIBRATION_WINDOWS = 3;
const unsigned long COUNTDOWN_MS    = 3000;  // 3 s hands-off delay before motion
const unsigned long TRAVEL_SETTLE_MS = 400;   // Include coast before applying the stop correction.
const unsigned long TURN_PAUSE_MS = 300;
const uint16_t MAX_TRAVEL_SAMPLES = 320; // 6.4 s at 50 Hz
const float CM_PER_SECOND_SQUARED_PER_G = 980.665f;
const float DEG_TO_RAD_F = 0.01745329252f;
const float PEAK_WINDOW_SECONDS = 0.20f;
const float SPEED_LIMIT_CMS = 25.0f;

// --- Status Codes (R16 Compliance) ---
enum ImuStatus {
  IMU_OK = 0,
  IMU_ERR_NOT_FOUND = 1,
  IMU_ERR_I2C_READ  = 2,
  IMU_ERR_NO_FRESH  = 3,
  IMU_ERR_BUS_LOW   = 4,
  IMU_ERR_CONFIG    = 5
};

struct Axes { float x, y, z; };
struct TravelSample { float seconds; Axes velocity, position; };
struct TravelEstimate { bool valid; float distanceCm, peakCms, samplePeakCms; };

// --- Test Modes & Internal Non-Blocking Phases ---
enum TestMode {
  MODE_IDLE,
  MODE_CALIBRATING,
  MODE_DRY_APPROACH,
  MODE_BOUNDARY_AUTO,
  MODE_BOUNDARY_MEASURE,
  MODE_UTURN_LEFT,
  MODE_IMU_RECOVERY,
  MODE_FAULT
};

enum SubPhase {
  PHASE_NONE,
  PHASE_COUNTDOWN,
  PHASE_APPROACH,
  PHASE_BRAKE_AT_TAPE,
  PHASE_PUSH_FORWARD,
  PHASE_PUSH_SETTLE,
  PHASE_WAIT_AT_PUSH_STOP,
  PHASE_RETREAT,
  PHASE_RETREAT_SETTLE,
  PHASE_TURN_1,
  PHASE_PAUSE_1,
  PHASE_SHIFT_20CM,
  PHASE_PAUSE_2,
  PHASE_TURN_2
};

// --- Explicit Prototypes for Custom Enum Types ---
ImuStatus initIMU();
const char* phaseLabel(SubPhase phase);
ImuStatus readImuSample(Axes& gyro, Axes& accel);
float     dot(const Axes& a, const Axes& b);
float     magnitude(const Axes& axes);
Axes      scaled(const Axes& axes, float scale);
Axes      minus(const Axes& a, const Axes& b);
Axes      cross(const Axes& a, const Axes& b);
Axes      readAxes(const uint8_t* data, float scale);
void      add(Axes& sum, const Axes& axes);
void      collectCalibrationSample(const Axes& gyro, const Axes& accel);
void      printAxes(const Axes& axes);
const char* imuStatusName(ImuStatus status);
Axes      horizontalAcceleration(const Axes& accel);
void      collectTravelSample(const Axes& accel, const Axes& gyro, uint32_t sampleUs);
void      startTravelEstimate();
TravelEstimate finishTravelEstimate();
void      printTravelEstimate(const TravelEstimate& estimate);
const char* imuSpeedResult(const TravelEstimate& estimate, bool missedSamples);
void      startManeuver(TestMode mode);
void      updateBoundarySensors();
void      enforceBoundaryDriveDeadline();
void      printBoundarySummary();

// --- Global State ---
uint8_t       imuAddr             = 0;
ImuStatus     lastImuStatus       = IMU_ERR_NOT_FOUND;
int           lastI2cErrCode      = 0; // 2 = address NACK, 3 = data NACK, 4 = bus error
int           imuFailCount        = 0;
unsigned long imuGlitchRecoveries = 0;
bool          imuCalibrated       = false;
bool          haveYawRate         = false;

Axes          gyroBias{}, headingUp{}, accelBaseline{}, lastAccel{};
float         currentHeading = 0.0f; // Integrated yaw angle (deg, CCW = +)
float         yawRateDps     = 0.0f; // Latest bias-corrected yaw rate (deg/s)
float         prevYawRateDps = 0.0f;
unsigned long lastImuPollUs  = 0;
unsigned long lastGoodImuUs  = 0;
unsigned long imuRecoveryWaitStartMs = 0;
uint8_t imuRecoveryAttempts = 0;

// Bias calibration accumulators
Axes          calGyroSum{}, calAccelSum{}, calFirstGyro{};
const char*   calRejectReason = nullptr;
uint8_t       calRejectedWindows = 0;
unsigned long calCount   = 0;
unsigned long calStartMs = 0;

// Active maneuver state
TestMode      activeMode     = MODE_IDLE;
SubPhase      activePhase    = PHASE_NONE;
unsigned long phaseStartMs   = 0;
unsigned long targetDriveMs  = 0;
unsigned long settleStartMs  = 0;
bool          inSettleWindow = false;
float         pivotStartHeading = 0.0f, pivotCheckpointError = 0.0f;
unsigned long pivotCheckMs = 0, pivotTimeoutMs = 0;
int           pivotDirection = 0, pivotPeakPwm = 0, pivotLastPwm = 0;
int           pivotMinPwm = 0;
uint32_t      pivotRampUs = 0;
float         appliedPivotPwm = 0.0f;
bool          reportPending  = false;
const char*   faultMessage   = nullptr;
const char*   wireRecoveryStatus = nullptr;

float startHeading  = 0.0f;
float targetHeading = 0.0f;
float maxAbsDrift   = 0.0f;
float turn1FinalErr = 0.0f;

// Diagnostics & trial counters
constexpr uint8_t LINE_PINS[] = {24, 25, 26, 27, 28, 29};
constexpr uint8_t DARK_LEVEL = HIGH;
constexpr uint16_t BENCH_SAMPLES = 200;
constexpr uint32_t BENCH_PERIOD_US = 2000;
constexpr uint8_t RIGHT_LINE_PINS = 0x07, LEFT_LINE_PINS = 0x38;
constexpr uint8_t BOTH_LINES = 0x03;
constexpr uint32_t LINE_SAMPLE_US = 1000;
constexpr uint8_t LINE_TAPE_SAMPLES = 12;  // About 12 ms, or 3 mm at 25 cm/s.
constexpr uint8_t LINE_CLEAR_SAMPLES = 3;
constexpr uint32_t APPROACH_TIMEOUT_MS = 4500;
uint32_t pushMs = 80;          // f: 80 ms moved all 10 cubes out on the Dec 3 practice run
uint32_t retreatMs = 900;      // r: reverse time, the line sensors are ignored
int retreatPwm = 150;          // v: reverse power (115 was hesitant on the floor)
constexpr int RETREAT_PWM_MAX = 200, RETREAT_STEER_MAX = 20;
bool practiceRun = false, clearanceEntered = false;
constexpr uint32_t PUSH_PAUSE_MS = 250;
constexpr float PUSH_OVERRUN_MARGIN_CM = 2.0f; // longest push may take the wheels at most this far past the outer edge (R3 limit 3)
constexpr float FASTEST_CMS = 25.0f;
constexpr uint8_t REQUIRED_TRIALS = 20;
constexpr int PUSH_PWM = 115;

uint8_t enabledLinePins = RIGHT_LINE_PINS | LEFT_LINE_PINS, rawLineHigh = 0;
uint8_t clearMask = 0, darkMask = 0, tapeMask = 0, detectMask = 0;
uint8_t stableLineHigh = 0, triggerLinePins = 0;
uint8_t floorChecked = 0, tapeChecked = 0;
uint8_t lineSamples[sizeof(LINE_PINS)]{};
bool benchCaptureActive = false;
uint16_t benchSampleCount = 0, benchDark[6]{}, benchFlips[6]{};
uint8_t benchPrevious = 0;
uint32_t benchLastUs = 0;
uint32_t lastLineSampleUs = 0, approachDetectionMs = 0;
bool tapeCheckPassed = false, dryRunComplete = false, clearanceReady = false;
float measuredClearanceCm = 0.0f;
uint8_t trialsStarted = 0, tapesDetected = 0, trialsScored = 0, trialsPassed = 0;
uint8_t pendingTrial = 0;
bool uturnReady = false;
char serialLine[48]{};
uint8_t serialLength = 0;
bool serialOverflow = false;

bool collectingTravel = false, travelOverflow = false;
uint16_t travelSampleCount = 0;
uint32_t travelStartUs = 0, travelLastUs = 0;
Axes travelFrameX{}, travelFrameY{}, travelFrameZ{};
Axes travelPreviousAccel{}, travelVelocity{}, travelPosition{};
TravelSample travelSamples[MAX_TRAVEL_SAMPLES];
TravelEstimate shiftEstimate{};

// ============================================================================
// SOFTWARE I2C (SDA D20 / SCL D21)
// ============================================================================
bool lineHigh(uint32_t pin) {
  const PinDescription& p = g_APinDescription[pin];
  return (p.pPort->PIO_PDSR & p.ulPin) != 0;
}

void releaseI2cLine(uint32_t pin) {
  const PinDescription& p = g_APinDescription[pin];
  PIO_SetInput(p.pPort, p.ulPin, 0);
}

void pullI2cLineLow(uint32_t pin) {
  const PinDescription& p = g_APinDescription[pin];
  PIO_SetOutput(p.pPort, p.ulPin, 0, 1, 0);
}

bool waitForI2cHigh(uint32_t pin) {
  const uint32_t startedUs = micros();
  while (!lineHigh(pin)) {
    if (micros() - startedUs >= I2C_CLOCK_RELEASE_US) return false;
    delayMicroseconds(1);
  }
  return true;
}

void startI2c() {
  pmc_enable_periph_clk(g_APinDescription[SDA].ulPeripheralId);
  releaseI2cLine(SDA);
  releaseI2cLine(SCL);
}

bool startI2cTransfer() {
  releaseI2cLine(SDA);
  delayMicroseconds(I2C_HALF_PERIOD_US);
  releaseI2cLine(SCL);
  if (!waitForI2cHigh(SCL) || !waitForI2cHigh(SDA)) {
    lastI2cErrCode = 4;
    return false;
  }
  delayMicroseconds(I2C_HALF_PERIOD_US);
  pullI2cLineLow(SDA);
  delayMicroseconds(I2C_HALF_PERIOD_US);
  pullI2cLineLow(SCL);
  return true;
}

bool stopI2cTransfer() {
  pullI2cLineLow(SCL);
  pullI2cLineLow(SDA);
  delayMicroseconds(I2C_HALF_PERIOD_US);
  releaseI2cLine(SCL);
  const bool clockReleased = waitForI2cHigh(SCL);
  delayMicroseconds(I2C_HALF_PERIOD_US);
  releaseI2cLine(SDA);
  delayMicroseconds(I2C_HALF_PERIOD_US);
  if (clockReleased && lineHigh(SDA)) return true;
  lastI2cErrCode = 4;
  return false;
}

bool clockI2cBit(bool releaseData, bool& sdaHigh) {
  if (releaseData) releaseI2cLine(SDA);
  else pullI2cLineLow(SDA);
  delayMicroseconds(I2C_HALF_PERIOD_US);
  releaseI2cLine(SCL);
  if (!waitForI2cHigh(SCL)) {
    lastI2cErrCode = 4;
    return false;
  }
  delayMicroseconds(I2C_HALF_PERIOD_US);
  sdaHigh = lineHigh(SDA);
  pullI2cLineLow(SCL);
  return true;
}

bool sendI2cByte(uint8_t value, int nackCode) {
  bool sdaHigh = false;
  for (uint8_t mask = 0x80; mask; mask >>= 1) {
    const bool bit = (value & mask) != 0;
    if (!clockI2cBit(bit, sdaHigh)) return false;
    if (bit && !sdaHigh) {
      lastI2cErrCode = 4;
      return false;
    }
  }
  if (!clockI2cBit(true, sdaHigh)) return false;
  if (!sdaHigh) return true;
  lastI2cErrCode = nackCode;
  return false;
}

bool receiveI2cByte(uint8_t& value, bool finalByte) {
  value = 0;
  bool sdaHigh = false;
  for (uint8_t bit = 0; bit < 8; ++bit) {
    if (!clockI2cBit(true, sdaHigh)) return false;
    value = (value << 1) | sdaHigh;
  }
  return clockI2cBit(finalByte, sdaHigh);
}

// Call only with motors stopped. Use the pull-ups to raise the lines.
const char* resetI2cBus() {
  startI2c();
  const bool clockFree = waitForI2cHigh(SCL);
  if (clockFree && !lineHigh(SDA)) {
    // I2C bus clear, UM10204 section 3.1.16.
    for (uint8_t pulse = 0; pulse < 9 && !lineHigh(SDA); ++pulse) {
      pullI2cLineLow(SCL);
      delayMicroseconds(10);
      releaseI2cLine(SCL);
      if (!waitForI2cHigh(SCL)) break;
      delayMicroseconds(10);
    }

    if (lineHigh(SCL) && lineHigh(SDA)) stopI2cTransfer();
  }
  startI2c();
  if (!lineHigh(SCL)) return "SCL still held low";
  if (!lineHigh(SDA)) return "SDA still held low";
  return "I2C reset, bus idle high";
}

const char* imuStatusName(ImuStatus status) {
  switch (status) {
    case IMU_OK: return "IMU_OK";
    case IMU_ERR_NOT_FOUND: return "IMU_ERR_NOT_FOUND";
    case IMU_ERR_I2C_READ: return "IMU_ERR_I2C_READ";
    case IMU_ERR_NO_FRESH: return "IMU_ERR_NO_FRESH";
    case IMU_ERR_BUS_LOW: return "IMU_ERR_BUS_LOW";
    case IMU_ERR_CONFIG: return "IMU_ERR_CONFIG";
  }
  return "IMU_ERR_UNKNOWN";
}

// ============================================================================
// SETUP & MAIN LOOP
// ============================================================================
#include "It3Safety.h"

bool it3BoxRun = false;
bool it3LoadRun = false;

void setup() {
  Serial.begin(115200);

  pinMode(LEFT_PWM_PIN, OUTPUT);
  pinMode(LEFT_DIR_PIN, OUTPUT);
  pinMode(RIGHT_PWM_PIN, OUTPUT);
  pinMode(RIGHT_DIR_PIN, OUTPUT);
  for (const uint8_t pin : LINE_PINS) pinMode(pin, INPUT);
  stopMotors();
  it3SetupInputs();
  printMenu();

  startI2c();
  if (it3BootWatchdog) {
    reportPending = true;
    enterFault("Watchdog reset. Motor outputs off. Send c to recover.");
    it3ReportReset();
    return;
  }
  watchdogReset();

  lastImuStatus = initIMU();
  if (lastImuStatus != IMU_OK) {
    reportPending = true;
    beginImuRecovery("IMU initialization failed.");
    return;
  }

  startCalibration();
}

void loop() {
  watchdogReset();
  if (!it3PollSafety(activePhase != PHASE_NONE)) return;
  enforceBoundaryDriveDeadline();
  handleSerialInput();
  updateBoundarySensors();
  if (activeMode == MODE_FAULT) return;
  if (activeMode == MODE_IMU_RECOVERY) {
    updateImuRecovery();
    return;
  }

  // Command handlers can reset timers, so take a fresh timestamp after them.
  const unsigned long nowUs = micros();
  if (nowUs - lastGoodImuUs > IMU_MAX_GAP_US) {
    if (lastImuStatus == IMU_OK) lastImuStatus = IMU_ERR_NO_FRESH;
    beginImuRecovery("No fresh IMU sample within 80 ms.");
    return;
  }

  // Poll at 50 Hz and stop the maneuver if fresh samples are lost.
  if (nowUs - lastImuPollUs >= IMU_SAMPLE_US) {
    lastImuPollUs = nowUs;

    Axes gyro, accel;
    lastImuStatus = readImuSample(gyro, accel);

    if (lastImuStatus != IMU_OK) {
      // The motors remain stopped until the full preflight window has clean samples.
      if (activePhase == PHASE_COUNTDOWN) phaseStartMs = millis();
      ++imuFailCount;
      const bool busError = lastImuStatus == IMU_ERR_BUS_LOW ||
                            lastImuStatus == IMU_ERR_I2C_READ;
      if (busError && imuFailCount >= 2) {
        beginImuRecovery("Repeated I2C errors.");
        return;
      }
      if (imuFailCount >= IMU_MAX_CONSEC_FAILS) {
        beginImuRecovery("Three consecutive IMU samples failed.");
        return;
      }
    } else {
      if (imuFailCount > 0) {
        imuGlitchRecoveries++;
        imuFailCount = 0;
      }

      const float dtSec = (nowUs - lastGoodImuUs) * 1e-6f;
      lastGoodImuUs = nowUs;
      lastAccel = accel;

      if (activeMode == MODE_CALIBRATING) {
        collectCalibrationSample(gyro, accel);
      } else if (imuCalibrated) {
        yawRateDps = YAW_SIGN * dot(minus(gyro, gyroBias), headingUp);
        if (haveYawRate) currentHeading += 0.5f * (prevYawRateDps + yawRateDps) * dtSec;
        prevYawRateDps = yawRateDps;
        haveYawRate = true;
        if (collectingTravel) collectTravelSample(accel, gyro, nowUs);
      }
    }
  }

  // Keep controller decisions on valid readings.
  enforceBoundaryDriveDeadline();
  updateBoundarySensors();
  if (imuFailCount == 0) updateTestController();
}

// ============================================================================
// IMU HANDLER (LSM6DS33 over software I2C, combined register reads)
// ============================================================================
ImuStatus initIMU() {
  imuAddr = 0;
  lastI2cErrCode = 0;
  if (!lineHigh(SDA) || !lineHigh(SCL)) return IMU_ERR_BUS_LOW;

  const uint8_t addrs[] = { LSM6_ADDR_HIGH, LSM6_ADDR_LOW };
  for (int attempt = 0; attempt < 3 && imuAddr == 0; attempt++) {
    for (uint8_t addr : addrs) {
      uint8_t who = 0;
      if (readRegisters(addr, REG_WHO_AM_I, &who, 1) && who == 0x69) {
        imuAddr = addr;
        break;
      }
    }
    if (imuAddr == 0) delay(20);
  }
  if (imuAddr == 0) return IMU_ERR_NOT_FOUND;

  uint8_t ctrl[3];
  if (!writeRegister(imuAddr, REG_CTRL3_C, CTRL3_CONFIG) ||
      !writeRegister(imuAddr, REG_CTRL1_XL, SAMPLE_CONFIG) ||
      !writeRegister(imuAddr, REG_CTRL2_G, SAMPLE_CONFIG) ||
      !readRegisters(imuAddr, REG_CTRL1_XL, ctrl, sizeof(ctrl)) ||
      ctrl[0] != SAMPLE_CONFIG || ctrl[1] != SAMPLE_CONFIG || ctrl[2] != CTRL3_CONFIG) {
    return IMU_ERR_CONFIG;
  }

  // Startup and explicit fault recovery run with motor outputs stopped.
  delay(100);
  lastImuPollUs  = micros();
  lastGoodImuUs  = lastImuPollUs;
  imuFailCount   = 0;
  lastI2cErrCode = 0;
  return IMU_OK;
}

ImuStatus readImuSample(Axes& gyro, Axes& accel) {
  lastI2cErrCode = 0;
  if (!waitForI2cHigh(SCL) || !waitForI2cHigh(SDA)) return IMU_ERR_BUS_LOW;
  uint8_t status = 0;
  if (!readRegisters(imuAddr, REG_STATUS, &status, 1)) {
    return lastI2cErrCode == 4 ? IMU_ERR_BUS_LOW : IMU_ERR_I2C_READ;
  }
  if ((status & 0x03) != 0x03) return IMU_ERR_NO_FRESH;

  uint8_t data[12];
  if (!readRegisters(imuAddr, REG_OUTX_L_G, data, sizeof(data))) {
    return lastI2cErrCode == 4 ? IMU_ERR_BUS_LOW : IMU_ERR_I2C_READ;
  }
  gyro = readAxes(data, GYRO_DPS_PER_LSB);
  accel = readAxes(data + 6, ACCEL_G_PER_LSB);
  return IMU_OK;
}

bool writeRegister(uint8_t addr, uint8_t reg, uint8_t val) {
  lastI2cErrCode = 0;
  if (!startI2cTransfer()) return false;
  const bool written = sendI2cByte(addr << 1, 2) &&
                       sendI2cByte(reg, 3) &&
                       sendI2cByte(val, 3);
  return stopI2cTransfer() && written;
}

bool readRegisters(uint8_t addr, uint8_t reg, uint8_t* data, uint8_t length) {
  lastI2cErrCode = 0;
  if (length == 0 || !startI2cTransfer()) return false;
  bool readOk = sendI2cByte(addr << 1, 2) &&
                sendI2cByte(reg, 3) &&
                startI2cTransfer() &&
                sendI2cByte((addr << 1) | 1, 2);
  for (uint8_t i = 0; readOk && i < length; ++i) {
    readOk = receiveI2cByte(data[i], i + 1 == length);
  }
  return stopI2cTransfer() && readOk;
}

int16_t raw16(const uint8_t* data) {
  return static_cast<int16_t>((static_cast<uint16_t>(data[1]) << 8) | data[0]);
}

Axes readAxes(const uint8_t* data, float scale) {
  return {raw16(data) * scale, raw16(data + 2) * scale, raw16(data + 4) * scale};
}

float dot(const Axes& a, const Axes& b) { return a.x*b.x + a.y*b.y + a.z*b.z; }
float magnitude(const Axes& axes) { return sqrtf(dot(axes, axes)); }
Axes scaled(const Axes& axes, float scale) { return {axes.x*scale, axes.y*scale, axes.z*scale}; }
Axes minus(const Axes& a, const Axes& b) { return {a.x-b.x, a.y-b.y, a.z-b.z}; }
Axes cross(const Axes& a, const Axes& b) {
  return {a.y*b.z - a.z*b.y, a.z*b.x - a.x*b.z, a.x*b.y - a.y*b.x};
}
void add(Axes& sum, const Axes& axes) { sum.x += axes.x; sum.y += axes.y; sum.z += axes.z; }

void printAxes(const Axes& axes) {
  Serial.print(axes.x, 3); Serial.print('/');
  Serial.print(axes.y, 3); Serial.print('/'); Serial.print(axes.z, 3);
}

void collectCalibrationSample(const Axes& gyro, const Axes& accel) {
  if (calCount == 0) calFirstGyro = gyro;
  const float accelG = magnitude(accel);
  if (!calRejectReason) {
    if (accelG < 0.85f || accelG > 1.15f) {
      calRejectReason = "Acceleration outside the stationary range.";
    } else if (magnitude(minus(gyro, calFirstGyro)) > 3.0f) {
      calRejectReason = "Gyro changed during calibration.";
    }
  }
  add(calGyroSum, gyro);
  add(calAccelSum, accel);
  ++calCount;
}

Axes horizontalAcceleration(const Axes& accel) {
  // Express acceleration in the segment's start frame, then subtract gravity.
  const Axes fixed = {dot(travelFrameX, accel), dot(travelFrameY, accel),
                      dot(travelFrameZ, accel)};
  const Axes linear = minus(fixed, accelBaseline);
  return scaled(minus(linear, scaled(headingUp, dot(linear, headingUp))),
                CM_PER_SECOND_SQUARED_PER_G);
}

void startTravelEstimate() {
  collectingTravel = true;
  travelOverflow = false;
  travelSampleCount = 1;
  travelSamples[0] = {};
  travelFrameX = {1.0f, 0.0f, 0.0f};
  travelFrameY = {0.0f, 1.0f, 0.0f};
  travelFrameZ = {0.0f, 0.0f, 1.0f};
  travelStartUs = travelLastUs = lastGoodImuUs;
  travelPosition = travelVelocity = {};
  travelPreviousAccel = horizontalAcceleration(lastAccel);
}

void collectTravelSample(const Axes& accel, const Axes& gyro, uint32_t sampleUs) {
  if (travelSampleCount == MAX_TRAVEL_SAMPLES) {
    travelOverflow = true;
    collectingTravel = false;
    return;
  }

  const float dt = (sampleUs - travelLastUs) * 1e-6f;
  // A fixed-frame axis rotates opposite the body when expressed in body coordinates.
  const Axes angle = scaled(minus(gyro, gyroBias), dt * DEG_TO_RAD_F);
  add(travelFrameX, cross(travelFrameX, angle));
  add(travelFrameY, cross(travelFrameY, angle));
  travelFrameX = scaled(travelFrameX, 1.0f / magnitude(travelFrameX));
  travelFrameZ = cross(travelFrameX, travelFrameY);
  travelFrameZ = scaled(travelFrameZ, 1.0f / magnitude(travelFrameZ));
  travelFrameY = cross(travelFrameZ, travelFrameX);

  const Axes acceleration = horizontalAcceleration(accel);
  const Axes previousVelocity = travelVelocity;
  add(travelVelocity, scaled(travelPreviousAccel, 0.5f * dt));
  add(travelVelocity, scaled(acceleration, 0.5f * dt));
  add(travelPosition, scaled(previousVelocity, 0.5f * dt));
  add(travelPosition, scaled(travelVelocity, 0.5f * dt));
  travelPreviousAccel = acceleration;
  travelLastUs = sampleUs;
  travelSamples[travelSampleCount++] = {
      (sampleUs - travelStartUs) * 1e-6f, travelVelocity, travelPosition};
}

TravelEstimate finishTravelEstimate() {
  collectingTravel = false;
  if (travelOverflow || travelSampleCount < 11 || fabsf(yawRateDps) > 3.0f ||
      magnitude(travelPreviousAccel) > 0.10f * CM_PER_SECOND_SQUARED_PER_G) {
    return {};
  }

  // The robot starts and ends at rest. Remove the residual end velocity as
  // a constant acceleration bias from the entire segment.
  const float duration = travelSamples[travelSampleCount - 1].seconds;
  if (duration < PEAK_WINDOW_SECONDS) return {};
  const Axes drift = scaled(travelVelocity, 1.0f / duration);
  const Axes correctedPosition = minus(travelPosition, scaled(travelVelocity, 0.5f * duration));
  float peakSpeed = 0.0f, samplePeak = 0.0f;
  uint16_t start = 0;
  for (uint16_t i = 1; i < travelSampleCount; ++i) {
    const TravelSample& end = travelSamples[i];
    samplePeak = max(samplePeak, magnitude(minus(end.velocity, scaled(drift, end.seconds))));
    if (end.seconds - travelSamples[start].seconds < PEAK_WINDOW_SECONDS) continue;
    while (end.seconds - travelSamples[start + 1].seconds >= PEAK_WINDOW_SECONDS) ++start;
    const TravelSample& begin = travelSamples[start];
    const Axes meanVelocity = scaled(minus(end.position, begin.position),
                                     1.0f / (end.seconds - begin.seconds));
    const Axes corrected = minus(meanVelocity, scaled(drift, 0.5f * (end.seconds + begin.seconds)));
    peakSpeed = max(peakSpeed, magnitude(corrected));
  }
  return {true, magnitude(correctedPosition), peakSpeed, samplePeak};
}

void printTravelEstimate(const TravelEstimate& estimate) {
  if (!estimate.valid) {
    Serial.print(" | IMU travel estimate unavailable");
    return;
  }
  Serial.print(" | IMU est "); Serial.print(estimate.distanceCm, 1);
  Serial.print(" cm, peak (200 ms) "); Serial.print(estimate.peakCms, 1); Serial.print(" cm/s");
}

const char* imuSpeedResult(const TravelEstimate& estimate, bool missedSamples) {
  if (!estimate.valid) return "UNAVAILABLE";
  if (estimate.peakCms > SPEED_LIMIT_CMS) return "OVER LIMIT";
  if (missedSamples || estimate.samplePeakCms > SPEED_LIMIT_CMS) return "RECHECK";
  return "WITHIN LIMIT";
}

// ============================================================================
// MOTOR HANDLER (Cytron Dual Channel, PWM limits)
// ============================================================================
void setMotors(int leftCmd, int rightCmd) {
  writeMotors(constrain(leftCmd, -MAX_PWM, MAX_PWM), constrain(rightCmd, -MAX_PWM, MAX_PWM));
}

void writeMotors(int leftCmd, int rightCmd) {
  if (!it3Enabled) {
    stopMotors();
    return;
  }
  digitalWrite(LEFT_DIR_PIN,  (leftCmd >= 0)  ? HIGH : LOW);
  digitalWrite(RIGHT_DIR_PIN, (rightCmd >= 0) ? HIGH : LOW);

  analogWrite(LEFT_PWM_PIN,  abs(leftCmd));
  analogWrite(RIGHT_PWM_PIN, abs(rightCmd));
}

void stopMotors() {
  analogWrite(LEFT_PWM_PIN, 0);
  analogWrite(RIGHT_PWM_PIN, 0);
}

// Heading-hold drive controller (preserves steering differential under MAX_PWM)
void driveStraightHold(float desiredHeading) {
  float err = wrapAngle(desiredHeading - currentHeading);
  if (fabs(err) > maxAbsDrift) maxAbsDrift = fabs(err);

  float corr = KP_HEADING * err - KD_HEADING * yawRateDps;
  int leftCmd  = (int)round(BASE_PWM - corr);
  int rightCmd = (int)round(BASE_PWM + corr);

  int peak = max(leftCmd, rightCmd);
  if (peak > MAX_PWM) {
    int excess = peak - MAX_PWM;
    leftCmd  -= excess;
    rightCmd -= excess;
  }
  if (leftCmd < 0)  leftCmd  = 0;
  if (rightCmd < 0) rightCmd = 0;

  setMotors(leftCmd, rightCmd);
}

// Reverse with the same heading hold as the approach. Both sides always stay in reverse.
void driveReverseHold(float desiredHeading) {
  const float err = wrapAngle(desiredHeading - currentHeading);
  const int corr = (int)round(constrain(KP_HEADING * err - KD_HEADING * yawRateDps,
                                        (float)-RETREAT_STEER_MAX, (float)RETREAT_STEER_MAX));
  writeMotors(-(retreatPwm + corr), -(retreatPwm - corr));
}

void startRetreat(uint32_t now) {
  phaseStartMs = now;
  activePhase = PHASE_RETREAT;
  driveReverseHold(targetHeading);
}

void startPivot(unsigned long now) {
  phaseStartMs = pivotCheckMs = now;
  pivotStartHeading = currentHeading;
  pivotCheckpointError = fabsf(targetHeading - pivotStartHeading);
  pivotTimeoutMs = TURN_90_TIMEOUT_MS;
  pivotDirection = pivotPeakPwm = pivotLastPwm = 0;
  pivotMinPwm = MIN_TURN_PWM;
  appliedPivotPwm = 0.0f;
  pivotRampUs = micros();
  inSettleWindow = false;
}

// Closed-loop turn. Success requires settling inside the angle tolerance.
bool runHeadingTurn(float desiredHeading) {
  const unsigned long now = millis();
  // Relative targets and the integrated heading are both unwrapped.
  const float err = desiredHeading - currentHeading;
  const float remaining = fabsf(err);

  // Scheduled IMU reads check bus health and stop the pivot if samples fail.
  if (now - phaseStartMs >= pivotTimeoutMs) {
    enterFault("Pivot turn timed out before settling.");
    return false;
  }

  if (remaining <= TURN_TOL_DEG) {
    stopMotors();
    pivotDirection = 0;
    if (fabsf(yawRateDps) > TURN_SETTLE_RATE_DPS) {
      inSettleWindow = false;
    } else if (!inSettleWindow) {
      inSettleWindow = true;
      settleStartMs = now;
    } else if (now - settleStartMs >= TURN_SETTLE_MS) {
      inSettleWindow = false;
      return true;
    }
    return false;
  }

  inSettleWindow = false;
  const int direction = err > 0.0f ? 1 : -1;
  const uint32_t nowUs = micros();
  const bool directionChanged = direction != pivotDirection;
  if (directionChanged) {
    stopMotors();
    pivotLastPwm = 0;
    appliedPivotPwm = 0.0f;
    pivotRampUs = nowUs;
    pivotMinPwm = MIN_TURN_PWM;
  }
  if (directionChanged || pivotCheckpointError - remaining >= PIVOT_PROGRESS_DEG) {
    pivotDirection = direction;
    pivotCheckpointError = remaining;
    pivotCheckMs = now;
    pivotMinPwm = max(MIN_TURN_PWM, pivotMinPwm - PIVOT_BOOST_RELEASE_PWM);
  }

  const float fraction = constrain(remaining / TURN_SLOW_ZONE_DEG, 0.0f, 1.0f);
  const int taperedPwm = MIN_TURN_PWM + (int)round((MAX_TURN_PWM - MIN_TURN_PWM) * fraction);
  int mag = max(taperedPwm, pivotMinPwm);
  // Give each duty time to break static friction. Release the extra duty
  // gradually as the turn progresses so a rolling wheel does not stick again.
  if (pivotLastPwm < mag) pivotCheckMs = now;
  const unsigned long timeWithoutProgress = now - pivotCheckMs;
  if (mag < PIVOT_BOOST_LIMIT_PWM && timeWithoutProgress >= PIVOT_BOOST_MS) {
    pivotMinPwm = min(mag + PIVOT_BOOST_PWM, PIVOT_BOOST_LIMIT_PWM);
    mag = pivotMinPwm;
    pivotCheckMs = now;
  } else if (mag == PIVOT_BOOST_LIMIT_PWM && timeWithoutProgress >= PIVOT_STALL_MS) {
    enterFault("Pivot stalled after boost.");
    return false;
  }

  const float rampStep = PIVOT_PWM_RISE_PER_SECOND * (nowUs - pivotRampUs) * 1e-6f;
  pivotRampUs = nowUs;
  appliedPivotPwm = min(static_cast<float>(mag), appliedPivotPwm + rampStep);
  pivotLastPwm = (int)round(appliedPivotPwm);
  pivotPeakPwm = max(pivotPeakPwm, pivotLastPwm);
  setMotors(-pivotLastPwm * direction, pivotLastPwm * direction);
  return false;
}

// ============================================================================
// NON-BLOCKING TEST STATE MACHINE
// ============================================================================
void startCalibration() {
  stopMotors();
  collectingTravel = false;
  faultMessage = nullptr;
  wireRecoveryStatus = nullptr;
  activeMode = MODE_CALIBRATING;
  activePhase = PHASE_NONE;
  imuFailCount = 0;
  imuGlitchRecoveries = 0;
  imuCalibrated = false;
  haveYawRate = false;
  calGyroSum = {};
  calAccelSum = {};
  calRejectReason = nullptr;
  calCount = 0;
  calStartMs = millis();
  lastImuPollUs = micros();
  lastGoodImuUs = lastImuPollUs;
  if (reportPending) Serial.println("Calibrating IMU. Keep the robot still for 10 s.");
}

bool boundaryIdle() {
  return activeMode == MODE_IDLE && !benchCaptureActive;
}

// Worst case: the whole push at 25 cm/s, starting from the measured dry-stop clearance.
bool pushFitsClearance() {
  return pushMs * 0.001f * FASTEST_CMS - measuredClearanceCm <= PUSH_OVERRUN_MARGIN_CM;
}

void printClearanceResult() {
  clearanceReady = pushFitsClearance();
  if (clearanceReady) Serial.println("Push-out armed. Return to the same start position on plain floor.");
  else {
    const int longest = (int)((measuredClearanceCm + PUSH_OVERRUN_MARGIN_CM) * 1000.0f / FASTEST_CMS) - 1;   // 1 ms less, so rounding cannot reject it
    Serial.print("Push-out disabled: the wheels could go too far. ");
    if (longest >= 50) { Serial.print("Longest allowed push: f "); Serial.println(longest); }
    else Serial.println("The dry stop is already too far over the tape.");
  }
}

void startManeuver(TestMode mode) {
  if (!boundaryIdle()) {
    Serial.println("Wait until idle. Send d for status, or s to stop.");
    return;
  }
  if (!imuCalibrated || lastImuStatus != IMU_OK || micros() - lastGoodImuUs > IMU_MAX_GAP_US) {
    reportPending = true;
    beginImuRecovery("Preflight requires a calibrated IMU with fresh data.");
    return;
  }
  if (!it3MotionReady()) {
    Serial.println("IT3 motion blocked. Verify battery and IR with d, initialize ToF with q, then arm with A.");
    return;
  }
  const bool floorReady = (it3BoxRun || it3LoadRun) ? floorChecked == BOTH_LINES : tapeCheckPassed;
  if (!floorReady || clearMask != BOTH_LINES || tapeMask != 0) {
    Serial.println("Check plain floor with d and tape with t. Both sensors must be clear at start.");
    return;
  }
  if (pendingTrial) {
    Serial.println("Score the previous trial with e before beginning another.");
    return;
  }
  if (mode == MODE_UTURN_LEFT && !uturnReady) {
    Serial.println("Complete and pass a push-out trial before using u.");
    return;
  }
  if (mode == MODE_BOUNDARY_AUTO || mode == MODE_BOUNDARY_MEASURE) {
    if (!clearanceReady) {
      Serial.println("Run b and record wheel clearance with k before enabling push-out.");
      return;
    }
    if (!practiceRun && trialsStarted >= REQUIRED_TRIALS) {
      Serial.println("20 approaches recorded. Send p for the summary.");
      return;
    }
  }

  stopMotors();
  it3MotionMinV = it3PackV;
  reportPending = true;
  activeMode = mode;
  activePhase = PHASE_COUNTDOWN;
  phaseStartMs = millis();
  maxAbsDrift = 0.0f;
  imuGlitchRecoveries = 0;
  detectMask = 0;
  triggerLinePins = 0;
  if (mode == MODE_DRY_APPROACH) {
    dryRunComplete = false;
    clearanceReady = false;
    measuredClearanceCm = 0.0f;
    clearanceEntered = false;
  }
  uturnReady = false;
  Serial.println("Starting in 3 s. Keep hands clear.");
}

void completeCalibration() {
  const float gravityLength = magnitude(calAccelSum);
  const char* reason = calRejectReason;
  if (!reason && calCount < MIN_CAL_SAMPLES) reason = "Too few fresh IMU samples.";
  if (!reason && gravityLength < 0.8f * calCount) reason = "Gravity direction was unstable.";
  if (reason) {
    if (++calRejectedWindows >= MAX_CALIBRATION_WINDOWS) {
      reportPending = true;
      enterFault(reason);
      return;
    }
    Serial.print("[CALIBRATION RETRY] ");
    Serial.println(reason);
    reportPending = true;
    startCalibration();
    return;
  }
  gyroBias = scaled(calGyroSum, 1.0f / calCount);
  accelBaseline = scaled(calAccelSum, 1.0f / calCount);
  headingUp = scaled(calAccelSum, 1.0f / gravityLength);
  imuCalibrated = true;
  imuRecoveryAttempts = 0;
  calRejectedWindows = 0;
  currentHeading = prevYawRateDps = yawRateDps = 0.0f;
  activeMode = MODE_IDLE;
  if (reportPending) {
    Serial.print("Calibration ready | Up XYZ ");
    printAxes(headingUp);
    Serial.println();
  }
  reportPending = false;
}

void completeManeuver() {
  activeMode = MODE_IDLE;
  activePhase = PHASE_NONE;
  reportPending = false;
}

void printLinePins(uint8_t mask) {
  if (mask & 0x01) Serial.print("left");
  if (mask == BOTH_LINES) Serial.print(", ");
  if (mask & 0x02) Serial.print("right");
  if (!mask) Serial.print("none");
}

void printLineReadings() {
  Serial.print("Right D24 D25 D26:");
  for (uint8_t i = 0; i < sizeof(LINE_PINS); ++i) {
    if (i == 3) Serial.print(" | Left D27 D28 D29:");
    Serial.print(rawLineHigh & (1u << i) ? " 1" : " 0");
  }
  Serial.print(" | dark "); printLinePins(darkMask);
  Serial.println();
}

void updateLineBench(uint32_t nowUs) {
  if (!benchCaptureActive || nowUs - benchLastUs < BENCH_PERIOD_US) return;
  benchLastUs = nowUs;
  for (uint8_t i = 0; i < sizeof(LINE_PINS); ++i) {
    const uint8_t bit = 1u << i;
    if (rawLineHigh & bit) ++benchDark[i];
    if (benchSampleCount && ((benchPrevious ^ rawLineHigh) & bit)) ++benchFlips[i];
  }
  benchPrevious = rawLineHigh;
  if (++benchSampleCount < BENCH_SAMPLES) return;

  benchCaptureActive = false;
  for (uint8_t i = 0; i < sizeof(LINE_PINS); ++i) {
    Serial.print('D'); Serial.print(LINE_PINS[i]);
    Serial.print(" dark "); Serial.print(benchDark[i]);
    Serial.print('/'); Serial.print(BENCH_SAMPLES);
    Serial.print(" | flips "); Serial.print(benchFlips[i]);
    if (benchDark[i] <= 4) Serial.println(" | LIGHT");
    else if (benchDark[i] >= BENCH_SAMPLES - 4) Serial.println(" | DARK");
    else Serial.println(" | MIXED");
  }
}

void updateBoundarySensors() {
  const uint32_t nowUs = micros();
  if (nowUs - lastLineSampleUs < LINE_SAMPLE_US) return;
  lastLineSampleUs = nowUs;
  const uint32_t now = millis();
  rawLineHigh = 0;
  for (uint8_t i = 0; i < sizeof(LINE_PINS); ++i) {
    if (digitalRead(LINE_PINS[i]) == DARK_LEVEL) rawLineHigh |= 1u << i;
  }
  updateLineBench(nowUs);
  const uint8_t activeHigh = rawLineHigh & enabledLinePins;
  darkMask = (activeHigh & LEFT_LINE_PINS ? 0x01 : 0) |
             (activeHigh & RIGHT_LINE_PINS ? 0x02 : 0);
  clearMask = BOTH_LINES ^ darkMask;

  for (uint8_t i = 0; i < sizeof(lineSamples); ++i) {
    const uint8_t bit = 1u << i;
    const bool wasHigh = (stableLineHigh & bit) != 0;
    const bool isHigh = (activeHigh & bit) != 0;
    const uint8_t requiredSamples = isHigh ? LINE_TAPE_SAMPLES : LINE_CLEAR_SAMPLES;
    if (wasHigh == isHigh) {
      lineSamples[i] = 0;
    } else if (++lineSamples[i] == requiredSamples) {
      stableLineHigh ^= bit;
      lineSamples[i] = 0;
    }
  }
  tapeMask = (stableLineHigh & LEFT_LINE_PINS ? 0x01 : 0) |
             (stableLineHigh & RIGHT_LINE_PINS ? 0x02 : 0);

  if (tapeMask && activePhase == PHASE_APPROACH) {
    stopMotors();
    detectMask = tapeMask;
    triggerLinePins = stableLineHigh;
    approachDetectionMs = now - phaseStartMs;
    if (activeMode != MODE_DRY_APPROACH && !practiceRun) ++tapesDetected;
    activePhase = PHASE_BRAKE_AT_TAPE;
    phaseStartMs = now;
  } else if (tapeMask && activeMode == MODE_UTURN_LEFT && activePhase != PHASE_COUNTDOWN) {
    enterFault("Tape detected during U-turn. Motors stopped.");
  }
}

void printBoundarySummary() {
  Serial.print("IT2 scored "); Serial.print(trialsScored);
  Serial.print('/'); Serial.print(trialsStarted);
  Serial.print(" | tape "); Serial.print(tapesDetected);
  Serial.print('/'); Serial.print(trialsStarted);
  Serial.print(" | passed "); Serial.print(trialsPassed);
  Serial.print('/'); Serial.print(REQUIRED_TRIALS);
  if (trialsStarted == REQUIRED_TRIALS) {
    if (pendingTrial) Serial.print(" | final measurement pending");
    else Serial.print(trialsPassed == REQUIRED_TRIALS ? " | IT2 PASS" : " | IT2 FAIL");
  }
  Serial.println();
}

void enforceBoundaryDriveDeadline() {
  const uint32_t now = millis();
  const uint32_t elapsed = now - phaseStartMs;
  if (activePhase == PHASE_APPROACH && elapsed >= APPROACH_TIMEOUT_MS) {
    enterFault("Approach timed out before tape was detected.");
  } else if (activePhase == PHASE_PUSH_FORWARD && elapsed >= pushMs) {
    stopMotors();
    activePhase = PHASE_PUSH_SETTLE;
    phaseStartMs = now;
  } else if (activePhase == PHASE_RETREAT && elapsed >= retreatMs) {
    stopMotors();
    activePhase = PHASE_RETREAT_SETTLE;
    phaseStartMs = now;
  }
}

void updateTestController() {
  const uint32_t now = millis();
  if (activeMode == MODE_CALIBRATING) {
    if (now - calStartMs >= CAL_DURATION_MS) completeCalibration();
    return;
  }
  if (activeMode == MODE_IDLE || activeMode == MODE_FAULT || activeMode == MODE_IMU_RECOVERY) return;
  const uint32_t elapsed = now - phaseStartMs;

  switch (activePhase) {
    case PHASE_COUNTDOWN:
      if (elapsed < COUNTDOWN_MS) return;
      if (!it3MotionReady() || (!it3BoxRun && !it3LoadRun && !tapeCheckPassed) ||
          clearMask != BOTH_LINES || tapeMask) {
        enterFault("Both sensors must be clear before starting.");
        return;
      }
      targetHeading = startHeading = currentHeading;
      phaseStartMs = now;
      if (activeMode == MODE_UTURN_LEFT) {
        targetHeading += 90.0f;
        activePhase = PHASE_TURN_1;
        startPivot(now);
      } else {
        if (activeMode != MODE_DRY_APPROACH && !practiceRun) ++trialsStarted;
        activePhase = PHASE_APPROACH;
        if (it3LoadRun) it3MotionMinV = it3PackV;
        startTravelEstimate();
      }
      break;

    case PHASE_APPROACH:
      if (it3LoadRun && elapsed >= 3000) {
        stopMotors();
        Serial.print("Battery load run complete | run minimum average ");
        Serial.print(it3MotionMinV, 3);
        Serial.println(" V | PWM commanded off");
        completeManeuver();
        it3LoadRun = false;
        break;
      }
      driveStraightHold(targetHeading);
      break;

    case PHASE_BRAKE_AT_TAPE: {
      if (elapsed < TRAVEL_SETTLE_MS) return;
      const TravelEstimate estimate = finishTravelEstimate();
      Serial.print("Tape detected after "); Serial.print(approachDetectionMs);
      Serial.print(" ms | inputs "); printLinePins(detectMask);
      for (uint8_t i = 0; i < sizeof(LINE_PINS); ++i) {
        if (triggerLinePins & (1u << i)) {
          Serial.print(" D"); Serial.print(LINE_PINS[i]);
        }
      }
      printTravelEstimate(estimate);
      Serial.print(" | approach IMU 25 cm/s check ");
      Serial.println(imuSpeedResult(estimate, imuGlitchRecoveries != 0));

      if (!tapeMask) Serial.println("Sensors clear after braking. Check whether they stopped before or crossed the tape.");
      if (estimate.valid && estimate.peakCms > SPEED_LIMIT_CMS) {
        enterFault("Approach IMU speed estimate above the limit. Push-out canceled.");
        return;
      }
      if (activeMode == MODE_DRY_APPROACH) {
        if (it3BoxRun || it3LoadRun) {
          enterFault("Boundary stopped IT3 approach early. Trial incomplete.");
          return;
        }
        dryRunComplete = true;
        Serial.println("Dry approach stopped. Measure wheel clearance to the tape's outer edge.");
        Serial.println("Enter k <clearance cm> with the smallest inside clearance.");
        completeManeuver();
      } else {
        if (practiceRun) Serial.print("PRACTICE, not counted");
        else { Serial.print("IT2 trial #"); Serial.print(trialsStarted); }
        Serial.println(activeMode == MODE_BOUNDARY_MEASURE ? " | measurement mode" : " | automatic");
        activePhase = PHASE_PUSH_FORWARD;
        phaseStartMs = millis();
        setMotors(PUSH_PWM, PUSH_PWM);
      }
      break;
    }

    case PHASE_PUSH_SETTLE:
      if (elapsed < PUSH_PAUSE_MS) return;
      if (activeMode == MODE_BOUNDARY_MEASURE) {
        activePhase = PHASE_WAIT_AT_PUSH_STOP;
        Serial.println("Motors off at push stop. Measure max wheel overrun and count cubes.");
        Serial.println("Clear the path behind the robot, then send n to retreat.");
      } else {
        startRetreat(now);
      }
      break;

    case PHASE_RETREAT:
      driveReverseHold(targetHeading);
      break;

    case PHASE_PUSH_FORWARD:
    case PHASE_WAIT_AT_PUSH_STOP:
      break;

    case PHASE_RETREAT_SETTLE:
      if (elapsed < TRAVEL_SETTLE_MS) return;
      if (tapeMask || clearMask != BOTH_LINES) {
        Serial.println("Note: the sensors are still on the tape. Reverse is too short, raise r.");
      }
      if (practiceRun) {
        Serial.print("PRACTICE done, not counted | push "); Serial.print(pushMs);
        Serial.print(" ms | retreat "); Serial.print(retreatMs); Serial.print(" ms at power "); Serial.println(retreatPwm);
        completeManeuver();
        break;
      }
      pendingTrial = trialsStarted;
      Serial.print("IT2 trial #"); Serial.print(pendingTrial);
      Serial.print(" motion complete | push "); Serial.print(pushMs);
      Serial.print(" ms | retreat "); Serial.print(retreatMs);
      Serial.println(" ms. Enter e <max wheel overrun cm> <cubes fully out of 10>.");
      completeManeuver();
      break;

    case PHASE_TURN_1:
      if (!runHeadingTurn(targetHeading)) return;
      turn1FinalErr = currentHeading - targetHeading;
      activePhase = PHASE_PAUSE_1;
      phaseStartMs = now;
      break;

    case PHASE_PAUSE_1:
      if (elapsed < TURN_PAUSE_MS) return;
      targetDriveMs = (unsigned long)round(20.0f * MS_PER_CM * SHIFT_DISTANCE_CORRECTION) + SHIFT_EXTRA_MS;
      activePhase = PHASE_SHIFT_20CM;
      phaseStartMs = now;
      startTravelEstimate();
      break;

    case PHASE_SHIFT_20CM:
      if (elapsed < targetDriveMs) {
        driveStraightHold(targetHeading);
      } else {
        stopMotors();
        activePhase = PHASE_PAUSE_2;
        phaseStartMs = now;
      }
      break;

    case PHASE_PAUSE_2:
      if (elapsed < TRAVEL_SETTLE_MS) return;
      shiftEstimate = finishTravelEstimate();
      targetHeading = startHeading + 180.0f;
      activePhase = PHASE_TURN_2;
      startPivot(now);
      break;

    case PHASE_TURN_2:
      if (!runHeadingTurn(targetHeading)) return;
      Serial.print("U-turn | first error "); Serial.print(turn1FinalErr, 2);
      Serial.print(" deg | final error "); Serial.print(currentHeading - targetHeading, 2);
      Serial.print(" deg | shift"); printTravelEstimate(shiftEstimate);
      Serial.println();
      completeManeuver();
      break;

    case PHASE_NONE:
      break;
  }
}

void printStatus() {
  const char* state = "READY";
  if (activeMode == MODE_FAULT) state = "FAULT";
  else if (activeMode == MODE_IMU_RECOVERY) state = "RECOVERING IMU";
  else if (activeMode == MODE_CALIBRATING) state = "CALIBRATING";
  else if (activeMode != MODE_IDLE) state = "RUNNING";
  else if (!imuCalibrated) state = "NEEDS CALIBRATION";
  Serial.print(state);
  Serial.print(activeMode == MODE_FAULT ? " | last sample " : " | ");
  Serial.print(imuStatusName(lastImuStatus));
  Serial.print(" | Software I2C D20/D21 | SDA/SCL "); Serial.print(lineHigh(SDA) ? 'H' : 'L');
  Serial.print('/'); Serial.print(lineHigh(SCL) ? 'H' : 'L');
  if (imuCalibrated) {
    Serial.print(" | Hdg "); Serial.print(currentHeading, 2);
    Serial.print(" deg | Rate "); Serial.print(yawRateDps, 2); Serial.print(" dps");
  }
  if (lastImuStatus == IMU_OK && micros() - lastGoodImuUs <= IMU_MAX_GAP_US) {
    Serial.print(" | Accel XYZ g "); printAxes(lastAccel);
  }
  if (lastI2cErrCode) { Serial.print(" | I2C code "); Serial.print(lastI2cErrCode); }
  if (faultMessage) { Serial.print(" | "); Serial.print(faultMessage); }
  if (wireRecoveryStatus) { Serial.print(" | "); Serial.print(wireRecoveryStatus); }
  Serial.println();
}

void stopBoundaryRun() {
  stopMotors();
  benchCaptureActive = false;
  collectingTravel = false;
  if (activePhase != PHASE_NONE) {
    Serial.print("Stopped in ");
    Serial.print(phaseLabel(activePhase));
    Serial.println(". Any started trial stays in the count.");
    completeManeuver();
  } else {
    Serial.println("Motors stopped.");
  }
}

void handleBoundaryCommand(const char* line) {
  const char command = line[0];
  if (!command) return;
  char extra;
  if (command != 'k' && command != 'e' && command != 'w' && command != 'f' && command != 'r' && command != 'v' && sscanf(line + 1, " %c", &extra) == 1) {
    Serial.println("Send ? for command format.");
    return;
  }

  switch (command) {
    case 'I':
      if (activePhase == PHASE_NONE && !it3Enabled) it3ToggleIrMonitor();
      else Serial.println("Disarm before enabling the IR monitor.");
      break;

    case 'q':
    case 'Q':
      if (!boundaryIdle()) {
        Serial.println("ToF initialization requires idle. Send c after a fault.");
        break;
      }
      it3Enabled = false;
      {
        const bool rightOnly = command == 'Q';
        const bool tofReady = it3InitTof(rightOnly);
        watchdogReset();
        Axes gyro, accel;
        lastImuStatus = readImuSample(gyro, accel);
        if (lastImuStatus == IMU_OK) {
          lastGoodImuUs = lastImuPollUs = micros();
          lastAccel = accel;
          haveYawRate = false;
        } else {
          beginImuRecovery("IMU sample unavailable after ToF setup.");
        }
        if (!tofReady) Serial.println("ToF initialization failed. See the diagnostic above.");
        else if (rightOnly) Serial.println("Right-only ToF bench check. Motion blocked. Send d for status.");
        else Serial.println("Both ToF initialized. Send d for status, then A to arm.");
      }
      break;

    case 'A':
      if (!boundaryIdle()) break;
      it3Enabled = false;
      if (!it3ArmMotion()) {
        Serial.println("Arm blocked. Check battery, IR, and both ToF sensors with d.");
      } else {
        Serial.println("IT3 armed. Send o for a box approach or b for a boundary approach.");
      }
      break;

    case 'o':
    case 'L':
      if (boundaryIdle()) {
        practiceRun = false;
        it3BoxRun = command == 'o';
        it3LoadRun = command == 'L';
      }
      startManeuver(MODE_DRY_APPROACH);
      break;

    case 'y':
      if (activePhase != PHASE_NONE) {
        Serial.println("Stop motion before a watchdog trial.");
        break;
      }
      it3Enabled = false;
      stopMotors();
      it3ForceWatchdog();
      break;

    case 'c':
      if (activePhase != PHASE_NONE) {
        Serial.println("Send s to stop before calibrating.");
        return;
      }
      if (it3BatteryLock) {
        Serial.println("Battery restart locked. Restore >= 6.7 V and press the physical start button.");
        break;
      }
      it3Enabled = false;
      it3EStop = false;
      reportPending = true;
      imuRecoveryAttempts = calRejectedWindows = 0;
      if (activeMode == MODE_FAULT || activeMode == MODE_IMU_RECOVERY) {
        stopMotors();
        wireRecoveryStatus = resetI2cBus();
        lastImuStatus = initIMU();
        if (lastImuStatus != IMU_OK) {
          beginImuRecovery("IMU re-init failed during calibration.");
          return;
        }
      }
      startCalibration();
      break;

    case 't':
      if (!boundaryIdle()) {
        Serial.println("Wait for the IMU and keep the motors off for the tape check.");
        break;
      }
      printLineReadings();
      if (floorChecked != BOTH_LINES) {
        Serial.println("First send d on plain floor and confirm both sensors read clear.");
        break;
      }
      tapeChecked |= darkMask & tapeMask;
      tapeCheckPassed = tapeChecked == BOTH_LINES;
      Serial.print("Tape check: "); printLinePins(tapeChecked);
      Serial.println(tapeCheckPassed
          ? " | both sides OK. Return to plain floor, then send b."
          : " | move the tape under the remaining sensor and send t again.");
      break;

    case 'w': {
      int right, left;
      if (!boundaryIdle() || sscanf(line + 1, " %d %d %c", &right, &left, &extra) != 2 ||
          right < 24 || right > 26 || left < 27 || left > 29) {
        Serial.println("While idle, send w <right pin 24-26> <left pin 27-29>.");
        break;
      }
      enabledLinePins = (1u << (right - 24)) | (1u << (left - 24));
      clearMask = darkMask = tapeMask = floorChecked = tapeChecked = 0;
      stableLineHigh = 0;
      for (uint8_t& count : lineSamples) count = 0;
      tapeCheckPassed = dryRunComplete = clearanceReady = uturnReady = false;
      Serial.print("Using right D"); Serial.print(right);
      Serial.print(" and left D"); Serial.println(left);
      break;
    }

    case 'l':
      if (!boundaryIdle()) {
        Serial.println("Sensor capture requires idle motors.");
        break;
      }
      stopMotors();
      benchSampleCount = 0;
      benchLastUs = micros();
      for (uint16_t& count : benchDark) count = 0;
      for (uint16_t& count : benchFlips) count = 0;
      benchCaptureActive = true;
      Serial.println("Capturing 200 sensor samples. Hold the surface still.");
      break;

    case 'b': if (boundaryIdle()) { practiceRun = false; it3BoxRun = it3LoadRun = false; } startManeuver(MODE_DRY_APPROACH); break;
    case 'g': if (boundaryIdle()) { practiceRun = false; it3BoxRun = it3LoadRun = false; } startManeuver(MODE_BOUNDARY_AUTO); break;
    case 'm': if (boundaryIdle()) { practiceRun = false; it3BoxRun = it3LoadRun = false; } startManeuver(MODE_BOUNDARY_MEASURE); break;
    case 'u': if (boundaryIdle()) { practiceRun = false; it3BoxRun = it3LoadRun = false; } startManeuver(MODE_UTURN_LEFT); break;
    case 'x':
      if (trialsStarted) { Serial.println("Counted trials have started. Practice is closed until a reset."); break; }
      if (boundaryIdle()) { practiceRun = true; it3BoxRun = it3LoadRun = false; }
      startManeuver(MODE_BOUNDARY_MEASURE);
      break;

    case 'f':
    case 'r':
    case 'v': {
      int value;
      const int low = command == 'v' ? 100 : 50;
      const int high = command == 'f' ? 600 : command == 'r' ? 2000 : RETREAT_PWM_MAX - RETREAT_STEER_MAX;
      if (!boundaryIdle() || sscanf(line + 1, " %d %c", &value, &extra) != 1 || value < low || value > high) {
        Serial.println("While idle, send f <push ms 50-600>, r <retreat ms 50-2000> or v <retreat power 100-180>.");
        break;
      }
      if (trialsStarted) { Serial.println("Locked: counted trials have started. Reset to change the settings."); break; }
      if (command == 'f') pushMs = value;
      else if (command == 'r') retreatMs = value;
      else retreatPwm = value;
      Serial.print("Push "); Serial.print(pushMs); Serial.print(" ms | retreat ");
      Serial.print(retreatMs); Serial.print(" ms at power "); Serial.println(retreatPwm);
      if (command == 'f' && dryRunComplete && clearanceEntered) printClearanceResult();
      break;
    }

    case 'k': {
      float clearance;
      if (!boundaryIdle() || !dryRunComplete || !tapeCheckPassed ||
          sscanf(line + 1, " %f %c", &clearance, &extra) != 1 ||
          !isfinite(clearance) || clearance < -100.0f || clearance > 100.0f) {
        Serial.println("After b, send k <wheel clearance cm> (inside is positive).");
        break;
      }
      measuredClearanceCm = clearance;
      clearanceEntered = true;
      printClearanceResult();
      break;
    }

    case 'n':
      if (activePhase != PHASE_WAIT_AT_PUSH_STOP || !tapeCheckPassed ||
          lastImuStatus != IMU_OK || micros() - lastGoodImuUs > IMU_MAX_GAP_US) {
        Serial.println("n needs a measurement stop and fresh IMU data.");
      } else {
        startRetreat(millis());
      }
      break;

    case 'e': {
      float overrun;
      int cubes;
      if (!pendingTrial || activePhase != PHASE_NONE ||
          sscanf(line + 1, " %f %d %c", &overrun, &cubes, &extra) != 2 ||
          !isfinite(overrun) || overrun < 0.0f || overrun > 100.0f || cubes < 0 || cubes > 10) {
        Serial.println("After motion completes, enter e <max overrun cm, 0 if none> <cubes out of 10>.");
        break;
      }
      const bool pass = overrun <= 3.0f && cubes >= 9;
      ++trialsScored;
      if (pass) ++trialsPassed;
      uturnReady = pass;
      Serial.print("IT2 evidence #"); Serial.print(pendingTrial);
      Serial.print(" | tape detected | measured max wheel overrun ");
      Serial.print(overrun, 2);
      Serial.print(" cm | cubes fully out "); Serial.print(cubes);
      Serial.println(pass ? "/10 | PASS" : "/10 | FAIL");
      pendingTrial = 0;
      printBoundarySummary();
      break;
    }

    case 'd':
      printStatus();
      it3PrintSafety();
      printLineReadings();
      if (boundaryIdle() && clearMask == BOTH_LINES && tapeMask == 0) floorChecked = BOTH_LINES;
      Serial.print("Floor check: "); Serial.print(floorChecked == BOTH_LINES ? "OK" : "pending");
      Serial.print(" | tape check: "); printLinePins(tapeChecked);
      Serial.print(" | enabled");
      for (uint8_t i = 0; i < sizeof(LINE_PINS); ++i) {
        if (enabledLinePins & (1u << i)) {
          Serial.print(" D"); Serial.print(LINE_PINS[i]);
        }
      }
      if (clearanceReady) {
        Serial.print(" | dry-stop clearance "); Serial.print(measuredClearanceCm, 1); Serial.print(" cm");
      }
      Serial.println();
      break;

    case 'p': printBoundarySummary(); break;
    case 's': stopBoundaryRun(); break;
    case '?': printMenu(); break;
    default: Serial.println("Unknown command. Send ? for options."); break;
  }
}

void handleSerialInput() {
  for (uint8_t count = 0; count < 24 && Serial.available() > 0; ++count) {
    const char ch = Serial.read();
    if (ch == '\r' || ch == '\n') {
      if (serialOverflow) Serial.println("Command too long. Send ? for options.");
      else {
        serialLine[serialLength] = '\0';
        handleBoundaryCommand(serialLine);
      }
      serialLength = 0;
      serialOverflow = false;
      continue;
    }
    if (serialLength == 0 && !serialOverflow && (ch == 's' || ch == 'S')) {
      stopBoundaryRun();
      continue;
    }
    if (serialLength < sizeof(serialLine) - 1) serialLine[serialLength++] = ch;
    else serialOverflow = true;
  }
}

const char* phaseLabel(SubPhase phase) {
  switch (phase) {
    case PHASE_COUNTDOWN: return "preflight";
    case PHASE_APPROACH: return "boundary approach";
    case PHASE_BRAKE_AT_TAPE: return "braking at tape";
    case PHASE_PUSH_FORWARD: return "push-out";
    case PHASE_PUSH_SETTLE: return "push-out settle";
    case PHASE_WAIT_AT_PUSH_STOP: return "measurement stop";
    case PHASE_RETREAT: return "retreat";
    case PHASE_RETREAT_SETTLE: return "retreat settle";
    case PHASE_TURN_1: return "first pivot";
    case PHASE_PAUSE_1: return "after first pivot";
    case PHASE_SHIFT_20CM: return "lane shift";
    case PHASE_PAUSE_2: return "after lane shift";
    case PHASE_TURN_2: return "second pivot";
    default: return nullptr;
  }
}

void haltForIssue(const char* msg, bool recoverImu) {
  stopMotors();
  const bool pivoting = activePhase == PHASE_TURN_1 || activePhase == PHASE_TURN_2;
  const char* phase = phaseLabel(activePhase);
  const bool uTurn = activeMode == MODE_UTURN_LEFT;
  const bool sdaWasHigh = lineHigh(SDA), sclWasHigh = lineHigh(SCL);
  const bool announce = reportPending || (recoverImu && imuRecoveryAttempts == 0);
  imuCalibrated = false;
  collectingTravel = false;
  activeMode = recoverImu ? MODE_IMU_RECOVERY : MODE_FAULT;
  activePhase = PHASE_NONE;
  faultMessage = msg;
  if (announce) {
    Serial.print(recoverImu ? "[IMU RECOVERY] " : "[FAULT] ");
    Serial.print(msg);
    if (phase) {
      Serial.print(uTurn ? " | U-turn " : " | ");
      Serial.print(phase);
    }
    if (pivoting) {
      Serial.print(" | pivot "); Serial.print(currentHeading - pivotStartHeading, 1);
      Serial.print('/'); Serial.print(targetHeading - pivotStartHeading, 1);
      Serial.print(" deg | peak PWM "); Serial.print(pivotPeakPwm);
      Serial.print(" | last PWM "); Serial.print(pivotLastPwm);
    }
    if (lastImuStatus != IMU_OK) {
      Serial.print(" | "); Serial.print(imuStatusName(lastImuStatus));
      if (lastI2cErrCode) { Serial.print(" | I2C code "); Serial.print(lastI2cErrCode); }
      Serial.print(" | fault SDA/SCL "); Serial.print(sdaWasHigh ? 'H' : 'L');
      Serial.print('/'); Serial.print(sclWasHigh ? 'H' : 'L');
    }
    if (wireRecoveryStatus) { Serial.print(" | "); Serial.print(wireRecoveryStatus); }
    Serial.println();
  }
  reportPending = false;
}

void enterFault(const char* msg) {
  it3Enabled = false;
  haltForIssue(msg, false);
}

void beginImuRecovery(const char* msg) {
  if (activePhase != PHASE_NONE) {
    it3Halt(msg, micros(), false);
    return;
  }
  it3Enabled = false;
  wireRecoveryStatus = nullptr;
  haltForIssue(msg, true);
  imuRecoveryWaitStartMs = millis();
}

void updateImuRecovery() {
  if (millis() - imuRecoveryWaitStartMs < IMU_RECOVERY_RETRY_MS) return;
  if (imuRecoveryAttempts >= MAX_IMU_RECOVERY_ATTEMPTS) {
    reportPending = true;
    enterFault("Automatic IMU recovery failed. Send d for details.");
    return;
  }

  ++imuRecoveryAttempts;
  wireRecoveryStatus = resetI2cBus();
  lastImuStatus = initIMU();
  if (lastImuStatus != IMU_OK) {
    imuRecoveryWaitStartMs = millis();
    return;
  }

  reportPending = true;
  startCalibration();
}

float wrapAngle(float deg) {
  while (deg >  180.0f) deg -= 360.0f;
  while (deg < -180.0f) deg += 360.0f;
  return deg;
}

void printMenu() {
  Serial.println("IT3 integrated safety | 115200 baud, New Line");
  Serial.println("I toggle IR flicker monitor while disarmed");
  Serial.println("q initialize both ToF | Q right-only ToF bench | A arm after checking d");
  Serial.println("o box approach | L battery load run | y watchdog stall");
  Serial.println("c calibrate IMU | d raw D24-D29 and floor check | t fixed HIGH tape check");
  Serial.println("l bench capture (motors off) | w <right pin> <left pin> selects channels");
  Serial.println("b dry approach | k <clearance cm> | g auto push and retreat");
  Serial.println("m pause for measurement | n retreat | e <overrun cm> <cubes out>");
  Serial.println("x practice push, not counted | f <push ms> | r <retreat ms> | v <retreat power>");
  Serial.println("p results | u optional left U-turn after a passing trial | s stop");
}
