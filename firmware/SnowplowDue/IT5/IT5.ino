// SYSC 4805 Team Cerulean - IT5 full-system run (proposal Table 10, I5). Copied from IT4.ino on 2026-12-09.
// The run state machine, start button, run timer and Nano LED link are in It5Run.h; this file keeps the IT4 code
// with small hooks marked "IT5". The IT4 bench commands still work while idle.
// Original IT4 header follows.
// SYSC 4805 Team Cerulean - IT4 obstacle detection, avoidance and yield (proposal Table 10, R6, R7).
// Built 2026-12-07 on the IT3 sketch (motor control, IMU heading hold, dual ToF, IR E_STOP with glitch filter,
// watchdog, battery). Adds ultrasonic D42/D43, Sharp A0/A1 and fusion in It4Obstacle.h.
//   S = static encounter: drive, ToF obstacle <= 30 cm -> AVOID (turn out 90, offset, turn back, follow the box
//       with the side Sharp, pass it), finish on the lane heading (+-5 deg). W <cm> sets the box width.
//   M = moving crossing: drive, ultrasonic object < 60 cm closing > 5 cm/s -> YIELD (stop), resume after 1 s clear.
// Original IT3 header follows.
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
int   BASE_PWM     = 82;    // 115 -> 95 -> 82 (2026-12-07, target ~14 cm/s): fresh battery ran 25-29 cm/s at 115 (R10 cap 25); old pack ran 8-12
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
// IT5 2026-12-09 20:4x: integral term. Dry run 13 held a steady -2.4 to -3.0 deg offset on every lane (P-only
// controller balancing the left/right motor mismatch), so lanes were visibly not parallel to the sides.
float KI_HEADING = 1.5f;    // PWM per (deg * s); bias reaches ~8 PWM in ~2 s at 2.5 deg
constexpr float HEADING_I_MAX = 25.0f;
float headingIntegral = 0.0f;
unsigned long headingIntegralUs = 0;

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
// IT4 bench trace: the left pivot took 5.8 s at the same duty the right pivot took 3.8 s.
constexpr int IT4_LEFT_PIVOT_FLOOR_PWM = 88;
constexpr int IT4_LEFT_PIVOT_MAX_PWM = 113;
constexpr int IT4_RIGHT_PIVOT_MAX_PWM = 100;
constexpr float IT4_PIVOT_TRIM_ABOVE_DPS = 30.0f;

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
  MODE_STATIC_AVOID,
  MODE_MOVING_YIELD,
  MODE_IMU_RECOVERY,
  MODE_FAULT,
  MODE_RUN          // IT5 full run (It5Run.h)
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
  PHASE_TURN_2,
  PHASE_S_APPROACH,
  PHASE_S_BRAKE,
  PHASE_S_TURN_OUT,
  PHASE_S_PAUSE_1,
  PHASE_S_OFFSET,
  PHASE_S_PAUSE_2,
  PHASE_S_TURN_BACK,
  PHASE_S_ALONG,
  PHASE_S_TAIL,
  PHASE_S_FINISH,
  PHASE_M_DRIVE,
  PHASE_M_YIELD,
  PHASE_M_RESUME,
  PHASE_M_FINISH,
  PHASE_RUN         // IT5 run step (It5Run.h owns the sub-step)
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
constexpr uint8_t LINE_TAPE_SAMPLES = 35;  // IT5 2026-12-09: was 12 ms. Grey specks on the white ceramic arena floor
// gave false tape events (dry run 2, operator; sensors sit very close to the floor). 35 ms = 8.75 mm at 25 cm/s,
// inside R2's 10 mm; ~5-6 mm at the measured 15-17 cm/s. Painter's tape gives hundreds of ms of dark.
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

// IT4: default to right D26 + left D29 (D25 read dark on plain floor and D28 is dead, 2026-12-07). w changes it.
// IT5 2026-12-09 19:46: right D26 read dark on plain white floor (stuck), so the default is now right D25 + left D29.
// Both read dark with the robot standing on tape (19:52).
bool it5AutoStartPending = false;
bool it5ResetStart = false;
uint16_t it5ImuBusClears = 0;
// 2026-12-10: right line sensor raised to ~1 cm and its board has no adjustment. Optional analog read of one right
// channel moved to A2 with a firmware threshold (command V). 0 = off (digital D24 as before).
constexpr uint8_t LINE_RIGHT_ANALOG_PIN = A2;
float lineRightThrV = 2.58f, lineRightLastV = 0.0f;   // 2026-12-10 00:50 recalibration: white 2.39-2.47 V, tape 2.69-2.81 V (00:09: white 2.17-2.27, tape 2.43-2.56 -> 2.35)
uint8_t enabledLinePins = (1u << 0) | (1u << 5), rawLineHigh = 0;   // 2026-12-10: right D24 back on (operator re-adjusting it); auto-off in CALIBRATE if dark;   // 2026-12-09 23:5x: operator: ignore the whole right line sensor (all channels read dark); left D29 only;   // 2026-12-09 23:0x: right D24 (D25 now sticks dark on floor, D26 stuck), left D29
uint8_t clearMask = 0, darkMask = 0, tapeMask = 0, detectMask = 0;
uint8_t stableLineHigh = 0, triggerLinePins = 0;
uint8_t floorChecked = 0, tapeChecked = 0;
uint8_t lineSamples[sizeof(LINE_PINS)]{};
// IT5 2026-12-09 20:3x: the filter is now TIME based. It counted samples, but samples come once per loop pass, so
// with a slow loop "35 samples" was several hundred ms and a fast tape crossing was rejected (dry runs 04 and 11).
uint32_t lineChangeSinceMs[sizeof(LINE_PINS)]{};
uint32_t lineSampleCount = 0;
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
#include "It4Obstacle.h"

bool it3BoxRun = false;
bool it3LoadRun = false;

// ---------------- IT4 trial state ----------------
constexpr float IT4_AVOID_CM = 30.0f;            // T6: ToF static obstacle within 30 cm
constexpr float IT4_DETECT_MIN_CM = 25.0f;       // R6: detect at >= 25 cm
constexpr float IT4_ROBOT_HALF_W_CM = 11.3f;     // R13: 226 mm wide with plow
constexpr float IT4_SHARP_TARGET_CM = 7.0f;   // 8 -> 7 (18:0x): box on the floor is only sensed out to ~8 cm      // hold 6-10 cm from the box side
constexpr float IT4_SHARP_MIN_CM = 6.0f, IT4_SHARP_MAX_CM = 10.0f;
constexpr float IT4_SHARP_GAIN_DEG_PER_CM = 1.5f, IT4_SHARP_MAX_DEG = 8.0f;
// 2026-12-07 after S03 (Sharp locked on to 13-16 cm noise, steered into the box corner, right ToF E_STOP at 8 cm):
constexpr float IT4_SHARP_VALID_MAX_CM = 12.0f;    // readings above this are treated as no target
constexpr float IT4_SHARP_TOWARD_MAX_DEG = 5.0f;   // gentle steering toward the box, firm steering away
constexpr float IT4_ENGAGE_AFTER_CM = 5.0f;        // 20 -> 5 cm after S11 (median filter now rejects noise; 20 cm gate ~= box side length)
constexpr float IT4_OFFSET_MARGIN_CM = 3.0f;       // extra sidestep for acceleration losses (4 -> 3 after Sharp fit: S06 passed at ~9.3 cm true)
// Lane checks on this course measured 20 cm of clearance at a 34 cm timing command
// and 12 cm at 24.5 cm. The operator measured about 6 cm of plow clearance at 19.7 cm;
// add 0.7 cm to the timing command for the full pass.
constexpr float IT4_SIDESTEP_TIMING_SCALE = 0.60f;
constexpr uint16_t IT4_PASS_GUARD_MM = 150;        // front-right ToF this close while passing = near contact, stop
constexpr uint8_t IT4_SHARP_ENGAGE_SAMPLES = 3, IT4_SHARP_CLEAR_SAMPLES = 12;   // 5 -> 12 after S23: mid-box dropouts of 3+ samples ended the pass early
// One bit per filtered update. Three hits can span intervening dropouts within this 16-sample window.
uint16_t it4SharpHitWindow = 0;
constexpr float IT4_TAIL_CM = 18.0f;             // drive on after the Sharp clears so the rear passes the box
constexpr float IT4_ALONG_MAX_CM = 120.0f;   // 80 -> 120: geometric pass is trigger + box + robot length + 5 (~77 cm)
constexpr float IT4_HEADING_TOL_DEG = 5.0f;      // R6 / T7
constexpr uint32_t IT4_S_APPROACH_TIMEOUT_MS = 15000;
// 2026-12-07: the robot drives at ~8 cm/s at BASE_PWM 115 (box 99.9 -> 52.1 cm in 6 s; M01 static closing 8.6 cm/s),
// not the 23.5 cm/s that MS_PER_CM assumes. Static legs are timed from the speed measured on the approach.
constexpr float IT4_SPEED_FALLBACK_CMS = 8.3f;
constexpr uint32_t IT4_ACCEL_EXTRA_MS = 300;
constexpr uint32_t IT4_M_DRIVE_BUDGET_MS = 6000; // total driving time per moving trial
constexpr uint32_t IT4_M_RESUME_MS = 1500;       // drive after a resume before ending the trial
constexpr uint32_t IT4_CLEAR_MS = 1000;          // R7 / T9: 1 s clear before resuming
constexpr uint32_t IT4_YIELD_MAX_MS = 15000;
constexpr uint32_t IT4_STOP_LIMIT_MS = 200;      // R7

bool it4Run = false, it4NewUs = false, it4NewSharp = false;
float it4BoxWidthCm = 25.4f;   // IT5: 25.4 x 16 cm box of the 19:26 IT4 pass (was 20). Set the arena box with W.
// 2026-12-07 after S11 (operator: robot stopped with the Sharp only just reaching the box; background reads ~12 cm,
// 0.47-0.49 V): the pass is timed from geometry, and the Sharp is only scored while it is beside the box.
float it4BoxLenCm = 16.0f;                         // box side along the direction of travel (operator, ruler)
constexpr float IT4_SHARP_BACK_CM = 14.2f;         // plow front edge to right Sharp lens (operator, ruler)
constexpr float IT4_ROBOT_LEN_CM = 26.2f;          // R13 length with plow
constexpr float IT4_REAR_MARGIN_CM = 5.0f;
uint16_t it4WinSamples = 0, it4WinPresent = 0;
float it4ClearTravel = 0;   // estimated travel when T7 clear was seen
float it4EngageTravel = 0;
float it4Pend[16]{};
uint8_t it4PendN = 0;
// The stationary 8 cm box measured 0.547-0.785 V. The existing distance fit maps 0.544 V to 8.9 cm
// and 0.521 V to 9.2 cm. Use those cutoffs to retain hysteresis above the observed background (up to 0.51 V).
constexpr float IT4_FIND_CM = 8.9f, IT4_LOST_CM = 9.2f, IT4_HOLD_CM = 7.0f;
int it4AvoidDir = 1;            // +1 = avoid to the left (box on the right), -1 = avoid to the right
uint8_t it4SharpSide = 1;       // Sharp facing the box: 0 left, 1 right
float it4TriggerCm = 0, it4FirstSeenCm = 0, it4UsAtTrigger = 0, it4FusedAtTrigger = 0;
const char* it4TriggerSrc = "";
uint16_t it4TriggerTofL = 0, it4TriggerTofR = 0;
float it4SharpMin = 99, it4SharpMax = 0;
uint8_t it4SharpMiss = 0;
bool it4SharpEngaged = false, it4SharpPassed = false;
bool it4StopAtLane = false;
uint32_t it4LastSharpCount = 0;
float it4OffsetCm = 0, it4SpeedCms = IT4_SPEED_FALLBACK_CMS;
bool it4SpeedMeasured = false, it4NearContact = false;
constexpr uint8_t IT4_TRACE_MAX = 120, IT4_TRACE_EVERY = 5;   // engaged Sharp samples every 50 ms
float it4Trace[IT4_TRACE_MAX]{};
uint8_t it4TraceN = 0, it4TraceSkip = 0, it4TraceEngageIdx = 0, it4TracePassIdx = 0;
uint16_t it4StaticTrials = 0, it4MovingTrials = 0;
// Moving / yield
uint32_t it4DriveUsedMs = 0, it4DriveLegStartMs = 0;
uint8_t it4Yields = 0;
bool it4HaveFirstYield = false;
float it4YieldClosing = 0, it4YieldCm = 0;
uint32_t it4YieldPwmOffUs = 0, it4YieldFromFirstNearMs = 0, it4YieldClearToResumeMs = 0;
uint32_t it4ClearSinceMs = 0, it4StaticSinceMs = 0, it4YieldStartMs = 0;
const char* it4MovingEnd = "";

constexpr uint16_t IT4_SHARP_BENCH_SAMPLES = 100;
uint16_t it4SharpBenchRemaining = 0, it4SharpBenchWindow = 0, it4SharpBenchHits = 0;
float it4SharpBenchMinV = 3.3f, it4SharpBenchMaxV = 0.0f;
float it4RearBenchMinV = 3.3f, it4RearBenchMaxV = 0.0f;
float it4RearBenchRawMinV = 3.3f, it4RearBenchRawMaxV = 0.0f;
bool it4SharpBenchAcquired = false;
// A0 measured near 0 V clear and at least 0.74 V with the 7 cm box held still.
constexpr float IT4_REAR_PRESENT_V = 0.45f, IT4_REAR_RELEASE_V = 0.30f;
uint16_t it4RearHitWindow = 0;
uint8_t it4RearLowSamples = 0;
bool it4RearTargetPresent = false;

bool it4SharpAcquire(uint16_t& window, bool hit) {
  window = static_cast<uint16_t>((window << 1) | hit);
  return hit && __builtin_popcount(static_cast<unsigned>(window)) >= IT4_SHARP_ENGAGE_SAMPLES;
}

void it4ServiceSensors() {
  if (it4UsUpdate()) { it4TrackFeed(); it4NewUs = true; }
  if (!it4SharpUpdate()) return;
  it4NewSharp = true;
  const float rearV = it4SharpV[0];
  if (!it4RearTargetPresent) {
    it4RearTargetPresent = it4SharpAcquire(it4RearHitWindow, rearV >= IT4_REAR_PRESENT_V && rearV <= 3.2f);
  } else if (rearV <= IT4_REAR_RELEASE_V || rearV > 3.2f) {
    if (++it4RearLowSamples >= IT4_SHARP_CLEAR_SAMPLES) {
      it4RearTargetPresent = false;
      it4RearHitWindow = 0;
      it4RearLowSamples = 0;
    }
  } else {
    it4RearLowSamples = 0;
  }
  if (!it4SharpBenchRemaining) return;
  if (activeMode != MODE_IDLE || it3Enabled) {
    it4SharpBenchRemaining = 0;
    return;
  }

  constexpr uint8_t rightSharp = 1;
  constexpr uint8_t rearSharp = 0;
  const float volts = it4SharpV[rightSharp];
  it4SharpBenchMinV = min(it4SharpBenchMinV, volts);
  it4SharpBenchMaxV = max(it4SharpBenchMaxV, volts);
  it4RearBenchMinV = min(it4RearBenchMinV, it4SharpV[rearSharp]);
  it4RearBenchMaxV = max(it4RearBenchMaxV, it4SharpV[rearSharp]);
  it4RearBenchRawMinV = min(it4RearBenchRawMinV, it4SharpRawV[rearSharp]);
  it4RearBenchRawMaxV = max(it4RearBenchRawMaxV, it4SharpRawV[rearSharp]);
  const bool hit = it4SharpSt[rightSharp] == IT4_SHARP_OK && it4SharpCm[rightSharp] <= IT4_FIND_CM;
  it4SharpBenchHits += hit;
  if (it4SharpAcquire(it4SharpBenchWindow, hit)) it4SharpBenchAcquired = true;
  if (--it4SharpBenchRemaining == 0) {
    Serial.print("Right Sharp bench | A1 "); Serial.print(it4SharpBenchMinV, 3);
    Serial.print('-'); Serial.print(it4SharpBenchMaxV, 3);
    Serial.print(" V | hits "); Serial.print(it4SharpBenchHits);
    Serial.print('/'); Serial.print(IT4_SHARP_BENCH_SAMPLES);
    Serial.print(" at <= "); Serial.print(IT4_FIND_CM, 1);
    Serial.println(it4SharpBenchAcquired ? " cm | ACQUIRED" : " cm | NO ACQUISITION");
    Serial.print("Rear Sharp bench | A0 "); Serial.print(it4RearBenchMinV, 3);
    Serial.print('-'); Serial.print(it4RearBenchMaxV, 3);
    Serial.print(" V filtered | "); Serial.print(it4RearBenchRawMinV, 3);
    Serial.print('-'); Serial.print(it4RearBenchRawMaxV, 3);
    Serial.print(" V before median | samples "); Serial.print(IT4_SHARP_BENCH_SAMPLES);
    Serial.println(it4RearTargetPresent ? " | TARGET PRESENT" : " | TARGET NOT DETECTED");
  }
}

uint16_t it4TofMinMm() {
  const uint16_t l = it3TofMm[0], r = it3TofMm[1];
  if (!l) return r;
  if (!r) return l;
  return min(l, r);
}

unsigned long it4DriveMsFor(float cm) {
  return (unsigned long)round(cm / it4SpeedCms * 1000.0f) + IT4_ACCEL_EXTRA_MS;
}

float it4TimedSidestepCm() {
  const float nominal = it4BoxWidthCm * 0.5f + IT4_ROBOT_HALF_W_CM + IT4_SHARP_TARGET_CM + IT4_OFFSET_MARGIN_CM;
  return nominal * IT4_SIDESTEP_TIMING_SCALE;
}

#include "It5Run.h"

void setup() {
  Serial.begin(115200);

  pinMode(LEFT_PWM_PIN, OUTPUT);
  pinMode(LEFT_DIR_PIN, OUTPUT);
  pinMode(RIGHT_PWM_PIN, OUTPUT);
  pinMode(RIGHT_DIR_PIN, OUTPUT);
  for (const uint8_t pin : LINE_PINS) pinMode(pin, INPUT);
  stopMotors();
  it3SetupInputs();
  it4SetupInputs();
  it5Setup();   // IT5: Nano link on Serial1 (D18), start button state
  // 2026-12-10 demo: no start button fitted. A press of the Due RESET button (reset type 4 = user reset) starts a run
  // once the 10 s boot calibration is done. Power-on (0) and watchdog (2, R15 -> FAULT) resets never start it.
  const uint32_t rstType = (RSTC->RSTC_SR & RSTC_SR_RSTTYP_Msk) >> RSTC_SR_RSTTYP_Pos;
  Serial.print("Boot reset type "); Serial.print(rstType); Serial.print(" (0 power-on, 2 watchdog, 3 software, 4 RESET button)");
  Serial.print(" | previous boot type "); Serial.println(GPBR->SYS_GPBR[5] >= 0x5A00 ? (int)(GPBR->SYS_GPBR[5] - 0x5A00) : -1);
  GPBR->SYS_GPBR[5] = 0x5A00 + rstType;
  // The Due cannot tell its RESET button from power-on or a serial connection here (USB plug dropped power on each
  // press, 01:1x). Demo rule: every boot except a watchdog reset (R15 -> FAULT) starts a run after boot calibration.
  // Bench: send s within 10 s of connecting to cancel.
  if (!it3BootWatchdog && rstType != 2) {
    it5ResetStart = it5AutoStartPending = true;
    Serial.println("IT5: DEMO AUTO START | run starts after the 10 s calibration (keep the robot still). Send s to cancel.");
  }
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
  it5Service();   // IT5: start button, run timer (DONE), LED link
  if (!it3PollSafety(it5Moving())) return;
  it4ServiceSensors();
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
      // 2026-12-10 run 35: SDA held low during a push-out at 6.5 V (motor noise) -> instant FAULT mid-run. In a run, clear
      // the bus (9 SCL pulses, microseconds, non-blocking) and use the next 20 ms sample; FAULT only after 4 in a row
      // (80 ms, inside R16's 100 ms). The IMU keeps its configuration, so no re-init is needed.
      if (busError && it5Running() && imuFailCount < 4) {
        wireRecoveryStatus = resetI2cBus();
        ++it5ImuBusClears;
        if (imuFailCount == 1) { Serial.print("IT5: IMU I2C error in run, bus cleared ("); Serial.print(wireRecoveryStatus);
                                 Serial.print("), total "); Serial.println(it5ImuBusClears); }
        return;
      }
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
        // 2026-12-07 after S17-S19: at the 17:0x battery swap the accelerometer Z reading flipped from -0.97 g to
        // +0.97 g while the gyro did not, so gyro.dot(up) inverted the yaw sign (robot turned ~70 deg CCW while the
        // heading read -77 deg). Yaw now uses gyro Z only, with the sign that was correct in every turn before the
        // swap (up = -Z then, so yaw = -gz). The IMU is mounted flat, so Z is the yaw axis either way.
        yawRateDps = YAW_SIGN * -(gyro.z - gyroBias.z);
        if (haveYawRate) currentHeading += 0.5f * (prevYawRateDps + yawRateDps) * dtSec;
        prevYawRateDps = yawRateDps;
        haveYawRate = true;
        if (collectingTravel) collectTravelSample(accel, gyro, nowUs);
        it5OnImuSample(gyro, accel);   // IT5 CALIBRATE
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

  // 2026-12-07 after S17/S18: hand test showed the yaw sign inverted (left 90 deg read -89.5 deg) after an IMU
  // NOT_FOUND event, with the accelerometer unchanged. The LSM6DS33 keeps registers across a Due reset, and
  // ORIENT_CFG_G (0x0B) can flip gyro axis signs. Print it, then clear it explicitly.
  {
    uint8_t orient = 0xFF;
    readRegisters(imuAddr, 0x0B, &orient, 1);
    Serial.print("IMU ORIENT_CFG_G (0x0B) was 0x"); Serial.print(orient, HEX);
    Serial.println(orient ? " -> clearing to 0x00 (gyro signs were altered)" : " (default)");
    if (orient && !writeRegister(imuAddr, 0x0B, 0x00)) return IMU_ERR_CONFIG;
  }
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

  const unsigned long nowUs = micros();
  float dt = headingIntegralUs ? (nowUs - headingIntegralUs) * 1e-6f : 0.0f;
  headingIntegralUs = nowUs;
  if (dt > 0.05f) dt = 0.0f;   // first call after a pivot/stop: no integration across the gap
  if (fabs(err) < 10.0f) headingIntegral = constrain(headingIntegral + KI_HEADING * err * dt, -HEADING_I_MAX, HEADING_I_MAX);
  float corr = KP_HEADING * err + headingIntegral - KD_HEADING * yawRateDps;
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
  // 2026-12-07 after S17 ('Pivot stalled after boost', operator: stopped part way, no humming): 4 Hz pivot trace.
  static unsigned long pivotTraceMs = 0;
  if (activeMode == MODE_STATIC_AVOID && now - pivotTraceMs >= 250) {
    pivotTraceMs = now;
    Serial.print("pivot t "); Serial.print(now - phaseStartMs); Serial.print(" ms | heading "); Serial.print(currentHeading, 1);
    Serial.print(" | remaining "); Serial.print(remaining, 1); Serial.print(" | pwm "); Serial.print(pivotLastPwm);
    Serial.print(" | min "); Serial.print(pivotMinPwm);
    Serial.print(" | yaw dps "); Serial.println(yawRateDps, 1);
  }

  // Scheduled IMU reads check bus health and stop the pivot if samples fail.
  if (now - phaseStartMs >= pivotTimeoutMs) {
    // IT5 2026-12-09 run 17: timed out 1.2 deg from target on a weak pack (spec R11 is +-3 deg). In a run, accept it.
    if (activeMode == MODE_RUN && remaining <= 3.0f) {
      stopMotors();
      Serial.print("IT5 pivot | timed out inside +-3 deg (error "); Serial.print(err, 2); Serial.println(" deg), accepted");
      return true;
    }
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
  const bool staticAvoid = activeMode == MODE_STATIC_AVOID || activeMode == MODE_RUN;   // IT5 uses the IT4 pivot tuning
  const int turnFloor = staticAvoid && direction > 0 ? IT4_LEFT_PIVOT_FLOOR_PWM : MIN_TURN_PWM;
  const int turnCeiling = staticAvoid
      ? (direction > 0 ? IT4_LEFT_PIVOT_MAX_PWM : IT4_RIGHT_PIVOT_MAX_PWM)
      : MAX_TURN_PWM;
  const uint32_t nowUs = micros();
  const bool directionChanged = direction != pivotDirection;
  if (directionChanged) {
    stopMotors();
    pivotLastPwm = 0;
    appliedPivotPwm = 0.0f;
    pivotRampUs = nowUs;
    pivotMinPwm = turnFloor;
  }
  if (directionChanged || pivotCheckpointError - remaining >= PIVOT_PROGRESS_DEG) {
    pivotDirection = direction;
    pivotCheckpointError = remaining;
    pivotCheckMs = now;
    pivotMinPwm = max(turnFloor, pivotMinPwm - PIVOT_BOOST_RELEASE_PWM);
  }

  const float fraction = constrain(remaining / TURN_SLOW_ZONE_DEG, 0.0f, 1.0f);
  int taperedPwm = turnFloor + (int)round((turnCeiling - turnFloor) * fraction);
  if (staticAvoid) {
    // Trim one PWM count per degree/second above the cruising rate.
    const float rateExcess = max(0.0f, yawRateDps * direction - IT4_PIVOT_TRIM_ABOVE_DPS);
    taperedPwm = max(turnFloor, taperedPwm - (int)round(rateExcess));
  }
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
  it4Run = mode == MODE_STATIC_AVOID || mode == MODE_MOVING_YIELD;
  if (mode == MODE_MOVING_YIELD && it4UsOk == 0) {
    Serial.println("IT4 moving trial blocked: no valid ultrasonic reading yet (check D42/D43 with d).");
    return;
  }
  const bool floorReady = (it3BoxRun || it3LoadRun || it4Run) ? floorChecked == BOTH_LINES : tapeCheckPassed;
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
    Serial.print(fabsf(headingUp.z) < 0.9f ? " | WARNING: IMU not flat, gyro-Z yaw may be wrong" : " | yaw = -gyro Z");
    Serial.println();
  }
  reportPending = false;
  if (it5AutoStartPending) {
    it5AutoStartPending = false;
    it5Begin(millis(), false, it5ResetStart ? "power-on / RESET (demo auto start after boot calibration)"
                                            : "serial G (auto start after recalibration)");
    it5ResetStart = false;
  }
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
  ++lineSampleCount;
  const uint32_t now = millis();
  rawLineHigh = 0;
  for (uint8_t i = 0; i < sizeof(LINE_PINS); ++i) {
    if (digitalRead(LINE_PINS[i]) == DARK_LEVEL) rawLineHigh |= 1u << i;
  }
  if (lineRightThrV > 0.0f) {   // analog right channel replaces D24 (bit 0); dark = higher voltage (less reflection)
    lineRightLastV = analogRead(LINE_RIGHT_ANALOG_PIN) * (3.3f / 4095.0f);
    rawLineHigh = (uint8_t)((rawLineHigh & ~1u) | (lineRightLastV > lineRightThrV ? 1u : 0u));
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
    const uint32_t requiredMs = isHigh ? LINE_TAPE_SAMPLES : LINE_CLEAR_SAMPLES;   // values are ms
    if (wasHigh == isHigh) {
      lineSamples[i] = 0;
      lineChangeSinceMs[i] = 0;
    } else {
      if (!lineChangeSinceMs[i]) lineChangeSinceMs[i] = now ? now : 1;
      if (lineSamples[i] < 255) ++lineSamples[i];
      if (now - lineChangeSinceMs[i] >= requiredMs) {
        stableLineHigh ^= bit;
        lineSamples[i] = 0;
        lineChangeSinceMs[i] = 0;
      }
    }
  }
  tapeMask = (stableLineHigh & LEFT_LINE_PINS ? 0x01 : 0) |
             (stableLineHigh & RIGHT_LINE_PINS ? 0x02 : 0);
  if (activeMode == MODE_RUN) {   // IT5: tape is a PUSH_OUT event (T3/T11), not a fault
    it5LineDebug(activeHigh);
    it5OnLine(it5MajorityMask(activeHigh));   // IT5: majority filter, not the 35 ms continuous filter
    return;
  }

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
  } else if (tapeMask && (activeMode == MODE_STATIC_AVOID || activeMode == MODE_MOVING_YIELD) &&
             activePhase != PHASE_COUNTDOWN) {
    enterFault("Tape detected during IT4 trial (T3/T11 would PUSH_OUT). Motors stopped.");
    Serial.print("IT4 line fault | confirmed HIGH:");
    for (uint8_t i = 0; i < sizeof(LINE_PINS); ++i) {
      if (stableLineHigh & (1u << i)) {
        Serial.print(" D"); Serial.print(LINE_PINS[i]);
      }
    }
    Serial.print(" | tape filter samples "); Serial.println(LINE_TAPE_SAMPLES);
    printLineReadings();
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
  if (activeMode == MODE_RUN && it5Update(now)) return;   // IT5: false lets the IT4 avoid phases below run
  const uint32_t elapsed = now - phaseStartMs;

  switch (activePhase) {
    case PHASE_COUNTDOWN:
      if (elapsed < COUNTDOWN_MS) return;
      if (!it3MotionReady() || (!it3BoxRun && !it3LoadRun && !it4Run && !tapeCheckPassed) ||
          clearMask != BOTH_LINES || tapeMask) {
        enterFault("Both sensors must be clear before starting.");
        return;
      }
      targetHeading = startHeading = currentHeading;
      phaseStartMs = now;
      if (activeMode == MODE_STATIC_AVOID) {
        it4FirstSeenCm = it4TriggerCm = 0;
        it4SharpMin = 99; it4SharpMax = 0;
        it4SharpHitWindow = 0;
        it4SharpMiss = 0;
        it4WinSamples = it4WinPresent = 0;
        it4ClearTravel = it4EngageTravel = 0;
        it4PendN = 0;
        it4SharpEngaged = it4SharpPassed = false;
        it4NearContact = false;
        it4TraceN = it4TraceSkip = it4TraceEngageIdx = it4TracePassIdx = 0;
        activePhase = PHASE_S_APPROACH;
        Serial.println("IT4 static: driving toward the box.");
      } else if (activeMode == MODE_MOVING_YIELD) {
        it4TrackReset();
        it4Yields = 0;
        it4HaveFirstYield = false;
        it4YieldClearToResumeMs = 0;
        it4DriveUsedMs = 0;
        it4DriveLegStartMs = now;
        it4MovingEnd = "";
        activePhase = PHASE_M_DRIVE;
        Serial.println("IT4 moving: driving, watching for a closing object within 60 cm.");
      } else if (activeMode == MODE_UTURN_LEFT) {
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

    // ---------------- IT4 static encounter ----------------
    case PHASE_S_APPROACH: {
      // 2026-12-07: the ToFs return no valid target from the team's test box (signal fail), while the ultrasonic
      // sees it clearly, so AVOID triggers on the fused front range (UT9 rule: smaller of ToF and ultrasonic).
      const char* src = "";
      const float fused = it4FrontCm(it3TofMm[0], it3TofMm[1], &src);
      if (fused > 0 && !it4FirstSeenCm && fused <= 100.0f) it4FirstSeenCm = fused;
      if (fused > 0 && fused <= IT4_AVOID_CM) {
        stopMotors();
        float speed;
        it4SpeedMeasured = it4ClosingSpeed(speed) && speed >= 3.0f && speed <= 30.0f;
        it4SpeedCms = it4SpeedMeasured ? speed : IT4_SPEED_FALLBACK_CMS;
        it4TriggerCm = fused;
        it4TriggerTofL = it3TofMm[0];
        it4TriggerTofR = it3TofMm[1];
        it4UsAtTrigger = it4UsStatus == IT4_US_OK ? it4UsCm : 0;
        it4FusedAtTrigger = it4FrontCm(it3TofMm[0], it3TofMm[1], &it4TriggerSrc);
        // Always avoid to the left so the box passes the RIGHT Sharp: the only VMA330 IR is on the left side
        // and E_STOPs at ~8 cm, which would trip on a box held at the 8 cm Sharp target on that side.
        it4AvoidDir = 1;
        it4SharpSide = 1;
        activePhase = PHASE_S_BRAKE;
        phaseStartMs = now;
        break;
      }
      if (elapsed >= IT4_S_APPROACH_TIMEOUT_MS) {
        enterFault("IT4 static: no obstacle within 30 cm before timeout.");
        return;
      }
      driveStraightHold(targetHeading);
      break;
    }

    case PHASE_S_BRAKE:
      if (elapsed < TRAVEL_SETTLE_MS) return;
      Serial.print("AVOID (T6) | trigger fused "); Serial.print(it4TriggerCm, 1);
      Serial.print(" cm (L/R mm "); Serial.print(it4TriggerTofL); Serial.print('/'); Serial.print(it4TriggerTofR);
      Serial.print(") | first sighting <= 1 m "); Serial.print(it4FirstSeenCm, 1);
      Serial.print(" cm | ultrasonic "); Serial.print(it4UsAtTrigger, 1);
      Serial.print(" cm | fused "); Serial.print(it4FusedAtTrigger, 1); Serial.print(" cm from "); Serial.print(it4TriggerSrc);
      Serial.print(" | R6 detect >= 25 cm: "); Serial.print(it4TriggerCm >= IT4_DETECT_MIN_CM ? "PASS" : "FAIL");
      Serial.print(" | avoid "); Serial.print(it4AvoidDir > 0 ? "left (box on right Sharp)" : "right (box on left Sharp)");
      Serial.print(" | speed "); Serial.print(it4SpeedCms, 1);
      Serial.println(it4SpeedMeasured ? " cm/s (measured on approach)" : " cm/s (fallback)");
      targetHeading = startHeading + 90.0f * it4AvoidDir;
      activePhase = PHASE_S_TURN_OUT;
      startPivot(now);
      break;

    case PHASE_S_TURN_OUT:
      if (!runHeadingTurn(targetHeading)) return;
      activePhase = PHASE_S_PAUSE_1;
      phaseStartMs = now;
      break;

    case PHASE_S_PAUSE_1:
      if (elapsed < TURN_PAUSE_MS) return;
      it4OffsetCm = it4TimedSidestepCm();
      targetDriveMs = it4DriveMsFor(it4OffsetCm);
      activePhase = PHASE_S_OFFSET;
      phaseStartMs = now;
      break;

    case PHASE_S_OFFSET:
      if (elapsed < targetDriveMs) {
        driveStraightHold(targetHeading);
      } else {
        stopMotors();
        activePhase = PHASE_S_PAUSE_2;
        phaseStartMs = now;
      }
      break;

    case PHASE_S_PAUSE_2:
      if (elapsed < TRAVEL_SETTLE_MS) return;
      targetHeading = startHeading;
      activePhase = PHASE_S_TURN_BACK;
      startPivot(now);
      break;

    case PHASE_S_TURN_BACK:
      if (!runHeadingTurn(targetHeading)) return;
      if (it4StopAtLane) {
        stopMotors();
        it3Enabled = false;
        it4StopAtLane = false;
        it4Run = false;
        completeManeuver();
        Serial.print("IT4 lane check stopped | timed sidestep ");
        Serial.print(it4OffsetCm, 1);
        Serial.print(" cm | heading error ");
        Serial.print(currentHeading - startHeading, 2);
        Serial.println(" deg | disarmed");
        return;
      }
      it4LastSharpCount = it4SharpCount;
      activePhase = PHASE_S_ALONG;
      phaseStartMs = now;
      break;

    case PHASE_S_ALONG: {
      // 2026-12-07 after S21: the box is FOUND by the Sharp, not by a timed window (time x approach speed misplaced
      // the window by >10 cm at 20 cm/s). Search starts halfway to the expected box start (excludes early phantoms);
      // Acquire after repeated filtered hits near each other. Confirm clearance after the required travel and dropouts.
      const float travel = elapsed > IT4_ACCEL_EXTRA_MS ? (elapsed - IT4_ACCEL_EXTRA_MS) * 0.001f * it4SpeedCms : 0.0f;
      const float boxStart = it4TriggerCm + IT4_SHARP_BACK_CM;   // expected Sharp travel to the box near corner
      const float boxEnd = boxStart + it4BoxLenCm;
      const bool searchOn = travel >= 0.5f * boxStart;
      const bool sharpOkNow = it4SharpSt[it4SharpSide] == IT4_SHARP_OK;
      const float sharpNow = sharpOkNow ? it4SharpCm[it4SharpSide] : 99.0f;
      if (it3TofMm[1] && it3TofMm[1] <= IT4_PASS_GUARD_MM) {
        stopMotors();
        Serial.print("NEAR CONTACT: front-right ToF "); Serial.print(it3TofMm[1]);
        Serial.println(" mm while passing. Stopped (trial FAIL).");
        it4NearContact = true;
        activePhase = PHASE_S_FINISH;
        phaseStartMs = now;
        break;
      }
      if (it4SharpCount != it4LastSharpCount) {
        it4LastSharpCount = it4SharpCount;
        if (++it4TraceSkip >= IT4_TRACE_EVERY) {   // filtered trace every 50 ms, 0 = no target
          it4TraceSkip = 0;
          if (it4TraceN < IT4_TRACE_MAX) it4Trace[it4TraceN++] = sharpOkNow ? sharpNow : 0.0f;
        }
        if (!it4SharpEngaged) {
          const bool hit = searchOn && sharpNow <= IT4_FIND_CM;
          if (it4SharpAcquire(it4SharpHitWindow, hit)) {
            it4SharpEngaged = true;
            it4EngageTravel = travel;
            it4TraceEngageIdx = it4TraceN;
            it4SharpMiss = 0; it4PendN = 0;
            Serial.print("Sharp found the box at travel "); Serial.print(travel, 1);
            Serial.print(" cm (expected "); Serial.print(boxStart, 1); Serial.print(") reading "); Serial.print(sharpNow, 1);
            Serial.println(" cm. Holding 7 cm.");
          }
        } else if (!it4SharpPassed) {
          if (sharpNow <= IT4_LOST_CM) {
            // a short gap that recovers was still beside the box: it counts in the gap statistics
            for (uint8_t k = 0; k < it4PendN; ++k) {
              ++it4WinSamples;   // S24 on: a dropout that recovers is counted (in range X/Y) but has no distance, so not in min/max
            }
            it4PendN = 0; it4SharpMiss = 0;
            it4SharpMin = min(it4SharpMin, sharpNow); it4SharpMax = max(it4SharpMax, sharpNow);
            ++it4WinSamples; ++it4WinPresent;
          } else {
            if (it4PendN < sizeof(it4Pend) / sizeof(it4Pend[0])) it4Pend[it4PendN++] = 99.0f;   // beyond sensing range
            if (++it4SharpMiss >= IT4_SHARP_CLEAR_SAMPLES && travel - it4EngageTravel >= 0.75f * it4BoxLenCm) {
              it4SharpPassed = true;
              it4ClearTravel = travel;
              it4TracePassIdx = it4TraceN;
              Serial.print("Sharp confirms the box is passed (T7 clear) at travel "); Serial.print(travel, 1);
              Serial.print(" cm, "); Serial.print(travel - it4EngageTravel, 1); Serial.println(" cm after finding it.");
            }
          }
        }
      }
      float steer = 0;
      if (it4SharpEngaged && !it4SharpPassed && sharpNow <= IT4_LOST_CM) {
        // + error = too far from the box: steer toward it gently; - = too close: steer away firmly
        steer = constrain(IT4_SHARP_GAIN_DEG_PER_CM * (sharpNow - IT4_HOLD_CM), -IT4_SHARP_MAX_DEG, IT4_SHARP_TOWARD_MAX_DEG)
                * -it4AvoidDir;
      }
      targetHeading = startHeading + steer;
      const float afterClear = it4ClearTravel + (IT4_ROBOT_LEN_CM - IT4_SHARP_BACK_CM) + IT4_REAR_MARGIN_CM;
      const bool neverFound = !it4SharpEngaged && travel >= boxEnd + 25.0f;
      if ((it4SharpPassed && travel >= afterClear) || neverFound) {
        stopMotors();
        targetHeading = startHeading;
        if (neverFound) {
          Serial.print("Sharp never found the box (needed "); Serial.print(IT4_SHARP_ENGAGE_SAMPLES);
          Serial.print(" of the last 16 filtered samples <= "); Serial.print(IT4_FIND_CM, 1);
          Serial.println(" cm). Stopped.");
        }
        else { Serial.print("Rear clear of the box at travel "); Serial.print(travel, 1); Serial.println(" cm."); }
        activePhase = PHASE_S_FINISH;
        phaseStartMs = now;
        break;
      }
      if (elapsed >= it4DriveMsFor(IT4_ALONG_MAX_CM)) {
        stopMotors();
        targetHeading = startHeading;
        Serial.println("Pass timeout (120 cm).");
        activePhase = PHASE_S_FINISH;
        phaseStartMs = now;
        break;
      }
      driveStraightHold(targetHeading);
      break;
    }

    case PHASE_S_TAIL:
      if (it3TofMm[1] && it3TofMm[1] <= IT4_PASS_GUARD_MM) {
        stopMotors();
        Serial.print("NEAR CONTACT: front-right ToF "); Serial.print(it3TofMm[1]);
        Serial.println(" mm while clearing the box. Stopped (trial FAIL).");
        it4NearContact = true;
        activePhase = PHASE_S_FINISH;
        phaseStartMs = now;
        break;
      }
      if (elapsed < targetDriveMs) {
        driveStraightHold(targetHeading);
      } else {
        stopMotors();
        activePhase = PHASE_S_FINISH;
        phaseStartMs = now;
      }
      break;

    case PHASE_S_FINISH: {
      if (elapsed < TRAVEL_SETTLE_MS) return;
      const float headErr = wrapAngle(currentHeading - startHeading);
      const bool sharpOk = it4SharpEngaged && it4SharpMin >= IT4_SHARP_MIN_CM && it4SharpMax <= IT4_SHARP_MAX_CM;
      ++it4StaticTrials;
      Serial.print("IT4 static #"); Serial.print(it4StaticTrials);
      Serial.print(" | R6 trigger "); Serial.print(it4TriggerCm, 1); Serial.print(" cm ");
      Serial.print(it4TriggerCm >= IT4_DETECT_MIN_CM ? "(>=25 PASS)" : "(>=25 FAIL)");
      Serial.print(" | avoid "); Serial.print(it4AvoidDir > 0 ? "left" : "right");
      Serial.print(" timed offset "); Serial.print(it4OffsetCm, 1); Serial.print(" cm");
      Serial.print(" | Sharp "); Serial.print(it4SharpSide ? "R" : "L");
      if (it4WinPresent) {
        Serial.print(" while following "); Serial.print(it4SharpMin, 1); Serial.print("-"); Serial.print(it4SharpMax, 1);
        Serial.print(" cm | 6-10 cm target "); Serial.print(sharpOk ? "met" : "excursion recorded");
        Serial.print(" | usable readings "); Serial.print(it4WinPresent); Serial.print("/"); Serial.print(it4WinSamples);
      } else if (it4SharpEngaged) {
        Serial.print(" acquired box | no usable tracking readings");
      } else {
        Serial.print(" never found box");
      }
      Serial.print(it4SharpPassed ? " | T7 clear confirmed" : " | T7 clear NOT confirmed");
      Serial.print(" | R6 final heading error "); Serial.print(headErr, 2);
      Serial.print(fabsf(headErr) <= IT4_HEADING_TOL_DEG ? " deg (+-5 PASS)" : " deg (+-5 FAIL)");
      if (it4NearContact) Serial.print(" | NEAR CONTACT guard stop (FAIL)");
      if (it4TraceN) {
        Serial.print(" | Sharp pass trace 50 ms (0=none), found at #"); Serial.print(it4TraceEngageIdx);
        Serial.print(" clear at #"); Serial.print(it4TracePassIdx); Serial.print(" of "); Serial.print(it4TraceN); Serial.print(':');
        for (uint8_t k = 0; k < it4TraceN; ++k) { Serial.print(' '); Serial.print(it4Trace[k], 1); }
      }
      Serial.print(" | speed "); Serial.print(it4SpeedCms, 1); Serial.print(" cm/s");
      Serial.println(" | contact: operator to record");
      completeManeuver();
      break;
    }

    // ---------------- IT4 moving crossing / yield ----------------
    case PHASE_M_DRIVE:
    case PHASE_M_RESUME: {
      // Long ECHO-HIGH holds are this module's no-target behaviour (bench 2026-12-07); not treated as a fault.
      const uint16_t tofMin = it4TofMinMm();
      if (tofMin && tofMin <= IT4_AVOID_CM * 10.0f) {
        stopMotors();
        it4MovingEnd = "ToF obstacle within 30 cm before a yield (T6 AVOID, not run in the M test)";
        activePhase = PHASE_M_FINISH;
        phaseStartMs = now;
        break;
      }
      if (it4NewUs) {
        it4NewUs = false;
        float closing;
        if (it4WinN && it4ClosingSpeed(closing) && closing > IT4_CLOSING_CMS) {
          const uint32_t detUs = micros();
          stopMotors();
          const uint32_t offUs = micros() - detUs;
          it4DriveUsedMs += now - it4DriveLegStartMs;
          ++it4Yields;
          const uint32_t fromFirst = now - it4FirstNearMs;
          if (!it4HaveFirstYield) {
            it4HaveFirstYield = true;
            it4YieldClosing = closing;
            it4YieldCm = it4UsCm;
            it4YieldPwmOffUs = offUs;
            it4YieldFromFirstNearMs = fromFirst;
          }
          Serial.print("YIELD (T8) #"); Serial.print(it4Yields);
          Serial.print(" | object "); Serial.print(it4UsCm, 1);
          Serial.print(" cm closing "); Serial.print(closing, 1);
          Serial.print(" cm/s | detection to PWM-off "); Serial.print(offUs);
          Serial.print(" us | first reading < 60 cm to stop "); Serial.print(fromFirst);
          Serial.println(fromFirst <= IT4_STOP_LIMIT_MS ? " ms (<=200 PASS)" : " ms (<=200 FAIL)");
          it4ClearSinceMs = 0;
          it4StaticSinceMs = 0;
          it4YieldStartMs = now;
          activePhase = PHASE_M_YIELD;
          phaseStartMs = now;
          break;
        }
      }
      const uint32_t legMs = now - it4DriveLegStartMs;
      if ((activePhase == PHASE_M_RESUME && elapsed >= IT4_M_RESUME_MS) ||
          it4DriveUsedMs + legMs >= IT4_M_DRIVE_BUDGET_MS) {
        stopMotors();
        it4MovingEnd = it4Yields ? "resumed and drove on (T9)" : "no closing object detected";
        activePhase = PHASE_M_FINISH;
        phaseStartMs = now;
        break;
      }
      driveStraightHold(targetHeading);
      break;
    }

    case PHASE_M_YIELD: {
      stopMotors();
      // Long ECHO-HIGH holds are this module's no-target behaviour (bench 2026-12-07); not treated as a fault.
      if (!it4NewUs) {
        if (elapsed >= IT4_YIELD_MAX_MS) {
          it4MovingEnd = "still yielding after 15 s";
          activePhase = PHASE_M_FINISH;
          phaseStartMs = now;
        }
        break;
      }
      it4NewUs = false;
      const uint16_t tofMin = it4TofMinMm();
      const bool usNear = it4UsStatus == IT4_US_OK && it4UsCm >= 2.0f && it4UsCm < IT4_NEAR_CM;
      const bool near = usNear || (tofMin && tofMin < IT4_NEAR_CM * 10.0f);
      if (near) {
        it4ClearSinceMs = 0;
        float closing;
        if (usNear && it4ClosingSpeed(closing) && fabsf(closing) <= IT4_CLOSING_CMS) {
          if (!it4StaticSinceMs) it4StaticSinceMs = now;
          if (now - it4StaticSinceMs >= IT4_STATIC_MS) {
            it4MovingEnd = "object stayed within 60 cm, |closing| <= 5 cm/s for 3 s (T10: static -> AVOID, not run in M test)";
            activePhase = PHASE_M_FINISH;
            phaseStartMs = now;
          }
        } else {
          it4StaticSinceMs = 0;
        }
      } else {
        it4StaticSinceMs = 0;
        if (!it4ClearSinceMs) it4ClearSinceMs = now;
        if (now - it4ClearSinceMs >= IT4_CLEAR_MS) {
          it4YieldClearToResumeMs = now - it4ClearSinceMs;
          Serial.print("RESUME (T9) | clear for "); Serial.print(it4YieldClearToResumeMs);
          Serial.print(" ms | yielded "); Serial.print(now - it4YieldStartMs); Serial.println(" ms");
          it4TrackReset();
          it4DriveLegStartMs = now;
          activePhase = PHASE_M_RESUME;
          phaseStartMs = now;
        }
      }
      if (elapsed >= IT4_YIELD_MAX_MS && activePhase == PHASE_M_YIELD) {
        it4MovingEnd = "still yielding after 15 s";
        activePhase = PHASE_M_FINISH;
        phaseStartMs = now;
      }
      break;
    }

    case PHASE_M_FINISH:
      if (elapsed < TRAVEL_SETTLE_MS) return;
      ++it4MovingTrials;
      Serial.print("IT4 moving #"); Serial.print(it4MovingTrials);
      Serial.print(" | yields "); Serial.print(it4Yields);
      if (it4HaveFirstYield) {
        Serial.print(" | first yield: "); Serial.print(it4YieldCm, 1); Serial.print(" cm, closing ");
        Serial.print(it4YieldClosing, 1); Serial.print(" cm/s, PWM-off "); Serial.print(it4YieldPwmOffUs);
        Serial.print(" us, first<60cm->stop "); Serial.print(it4YieldFromFirstNearMs);
        Serial.print(it4YieldFromFirstNearMs <= IT4_STOP_LIMIT_MS ? " ms (PASS)" : " ms (FAIL)");
        if (it4YieldClearToResumeMs) {
          Serial.print(" | clear->resume "); Serial.print(it4YieldClearToResumeMs); Serial.print(" ms");
        }
      }
      Serial.print(" | end: "); Serial.print(it4MovingEnd);
      Serial.print(" | final heading error "); Serial.print(wrapAngle(currentHeading - startHeading), 2);
      Serial.println(" deg | contact: operator to record");
      completeManeuver();
      break;

    case PHASE_NONE:
    case PHASE_RUN:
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
  if (it5AutoStartPending) { it5AutoStartPending = false; Serial.println("IT5: pending auto-start cancelled."); }   // 2026-12-10 run 29
  if (activeMode == MODE_RUN) { it5Abort(); return; }   // IT5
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
  if (command != 'k' && command != 'e' && command != 'w' && command != 'f' && command != 'r' && command != 'v' && command != 'W' && command != 'O' && command != 'Z' && command != 'T' && command != 'B' && command != 'K' && command != 'V' && sscanf(line + 1, " %c", &extra) == 1) {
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
      it5Done = false;   // IT5: c leaves DONE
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

    case 'V': {   // V: read A2 (right line analog) 100x; V <volts>: dark threshold on (0 = off)
      float v;
      if (sscanf(line + 1, "%f", &v) == 1) {
        lineRightThrV = v < 0 ? 0 : v;
        Serial.print("Right line analog A2 threshold "); Serial.print(lineRightThrV, 3);
        Serial.println(lineRightThrV > 0 ? " V (dark above), replaces D24" : " (off, digital D24)");
        break;
      }
      float mn = 9, mx = 0, sum = 0;
      for (int k = 0; k < 100; ++k) {
        const float a = analogRead(LINE_RIGHT_ANALOG_PIN) * (3.3f / 4095.0f);
        mn = min(mn, a); mx = max(mx, a); sum += a;
      }
      Serial.print("Right line A2 | min "); Serial.print(mn, 3); Serial.print(" avg "); Serial.print(sum / 100, 3);
      Serial.print(" max "); Serial.print(mx, 3); Serial.print(" V | threshold "); Serial.println(lineRightThrV, 3);
      break;
    }
    case 'J':
      if (!boundaryIdle() || it3Enabled) {
        Serial.println("Sharp bench capture requires idle, disarmed motors.");
        break;
      }
      it4SharpBenchWindow = it4SharpBenchHits = 0;
      it4SharpBenchMinV = 3.3f;
      it4SharpBenchMaxV = 0.0f;
      it4RearBenchMinV = it4RearBenchRawMinV = 3.3f;
      it4RearBenchMaxV = it4RearBenchRawMaxV = 0.0f;
      it4SharpBenchAcquired = false;
      it4SharpBenchRemaining = IT4_SHARP_BENCH_SAMPLES;
      break;

    case 'S':
    case 'H':
      if (boundaryIdle()) {
        practiceRun = false;
        it3BoxRun = it3LoadRun = false;
        it4StopAtLane = command == 'H';
      }
      startManeuver(MODE_STATIC_AVOID);
      break;
    case 'M': if (boundaryIdle()) { practiceRun = false; it3BoxRun = it3LoadRun = false; } startManeuver(MODE_MOVING_YIELD); break;
    case 'W': {
      float width, len = it4BoxLenCm;
      const int got = sscanf(line + 1, " %f %f %c", &width, &len, &extra);
      if (!boundaryIdle() || got < 1 || got > 2 || width < 5.0f || width > 60.0f || len < 3.0f || len > 60.0f) {
        Serial.println("While idle, send W <box width cm 5-60> [box length cm 3-60].");
        break;
      }
      it4BoxWidthCm = width;
      it4BoxLenCm = len;
      Serial.print("Box length "); Serial.print(it4BoxLenCm, 1); Serial.print(" cm | width "); Serial.print(it4BoxWidthCm, 1);
      Serial.print(" cm | timed sidestep "); Serial.print(it4TimedSidestepCm(), 1);
      Serial.println(" cm");
      break;
    }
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
      it4PrintSensors();
      Serial.println(it4RearTargetPresent ? "Rear Sharp target present" : "Rear Sharp target not detected");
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
      it5AfterLongPrint();   // IT5: d no longer trips the 80 ms IMU check while idle
      break;

    // ---------------- IT5 ----------------
    case 'G':
      // 2026-12-09 (operator): the ToF reset that fixes the right ToF is done on every start. From FAULT (or with the
      // IMU uncalibrated) G first runs the c recalibration, then starts by itself when calibration is ready.
      if (activeMode == MODE_FAULT || (activeMode == MODE_IDLE && !imuCalibrated)) {
        Serial.println("IT5: G from FAULT/uncalibrated -> recalibrating (c), run starts automatically when ready.");
        it5AutoStartPending = true;
        handleBoundaryCommand("c");
        break;
      }
      it5Begin(millis(), false, "serial G (bench start, not the button)");
      break;
    case 'U': it5Begin(millis(), true, "serial U (single U-turn test)"); break;
    case 'P': it5PrintLog(Serial); break;
    case 'K': {   // IT5 2026-12-09: runtime BASE_PWM for weak packs (run 08 crawled at ~5 cm/s at 82). Resets on reboot.
      int v;
      if (!boundaryIdle() || sscanf(line + 1, " %d %c", &v, &extra) != 1 || v < 60 || v > 140) {
        Serial.println("While idle, send K <BASE_PWM 60-140>. Default 82. Fresh pack ran 25-29 cm/s at 115 (over R10).");
        break;
      }
      BASE_PWM = v;
      it5PwmRef = v;   // IT5 runs: reference power at 6.4 V, battery-compensated
      Serial.print("BASE_PWM "); Serial.print(v);
      Serial.println(v == 82 ? " (default)" : " | TEST setting, speed unmeasured, resets to 82 on reboot");
      break;
    }
    case 'X':   // IT5 2026-12-09: no start button fitted; serial stands in for it to clear the battery lock (R17 voltage rule kept)
      if (!it3BatteryLock) { Serial.println("Battery restart is not locked."); break; }
      if (it3BatteryCount == 8 && it3PackV >= it3LowBattV + 0.1f) {
        it3BatteryLock = false;
        GPBR->SYS_GPBR[3] = 0;
        Serial.print("Battery lock cleared by serial X (stands in for the start button) | average ");
        Serial.print(it3PackV, 3); Serial.print(" V >= "); Serial.print(it3LowBattV + 0.1f, 2);
        Serial.println(it3LowBattV < 6.6f ? " V (TEST-ONLY limit). Send c." : " V (R17). Send c.");
      } else {
        Serial.print("Battery lock kept: average "); Serial.print(it3PackV, 3); Serial.print(" V, needs ");
        Serial.print(it3LowBattV + 0.1f, 2); Serial.println(" V.");
      }
      break;
    case 'B': {
      float v;
      if (!boundaryIdle() || sscanf(line + 1, " %f %c", &v, &extra) != 1 || v < 5.5f || v > 6.6f) {
        Serial.println("While idle, send B <low-battery cut-off V 5.5-6.6>. 6.6 is R17; lower is TEST-ONLY.");
        break;
      }
      it3LowBattV = v;
      Serial.print("Low-battery cut-off "); Serial.print(v, 2);
      Serial.println(v < 6.6f ? " V | below R17 6.6 V (demo build default is 5.8 V)." : " V (R17)");
      break;
    }
    case 'O': {
      char side;
      if (!boundaryIdle() || sscanf(line + 1, " %c %c", &side, &extra) != 1 || (side != 'L' && side != 'R')) {
        Serial.println("While idle, send O L or O R (first lane shift to the robot's left or right).");
        break;
      }
      it5FirstDir = side == 'L' ? 1 : -1;
      Serial.print("First lane shift: "); Serial.println(side == 'L' ? "left" : "right");
      break;
    }
    case 'Z': {
      int ms;
      if (!boundaryIdle() || sscanf(line + 1, " %d %c", &ms, &extra) != 1 || ms < 0 || ms > 5000) {
        Serial.println("While idle, send Z <lane shift drive ms 0-5000> (0 = from speed).");
        break;
      }
      it5ShiftMsSet = ms;
      Serial.print("Lane shift drive "); Serial.print(it5ShiftMsNow(), 0); Serial.println(ms ? " ms (set)" : " ms (from speed)");
      break;
    }
    case 'T': {
      int sec;
      if (!boundaryIdle() || sscanf(line + 1, " %d %c", &sec, &extra) != 1 || sec < 10 || sec > 290) {
        Serial.println("While idle, send T <run seconds 10-290>. Scored IT5 runs use 290.");
        break;
      }
      it5RunMs = sec * 1000UL;
      Serial.print("Run length "); Serial.print(sec); Serial.println(sec == 290 ? " s" : " s (staged run, not a scored IT5 run)");
      break;
    }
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
    if (serialLength == 0 && !serialOverflow && ch == 's') {   // IT4: uppercase S is the static trial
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
    case PHASE_S_APPROACH: return "IT4 static approach";
    case PHASE_S_BRAKE: return "IT4 brake before AVOID";
    case PHASE_S_TURN_OUT: return "IT4 AVOID turn out";
    case PHASE_S_PAUSE_1: return "IT4 after turn out";
    case PHASE_S_OFFSET: return "IT4 AVOID sidestep";
    case PHASE_S_PAUSE_2: return "IT4 after sidestep";
    case PHASE_S_TURN_BACK: return "IT4 AVOID turn back";
    case PHASE_S_ALONG: return "IT4 passing box (Sharp)";
    case PHASE_S_TAIL: return "IT4 clearing rear";
    case PHASE_S_FINISH: return "IT4 static finish";
    case PHASE_M_DRIVE: return "IT4 moving drive";
    case PHASE_M_YIELD: return "IT4 YIELD";
    case PHASE_M_RESUME: return "IT4 resumed";
    case PHASE_M_FINISH: return "IT4 moving finish";
    case PHASE_RUN: return "IT5 run";
    default: return nullptr;
  }
}

void haltForIssue(const char* msg, bool recoverImu) {
  if (activeMode == MODE_RUN) it5OnFault(msg);   // IT5: T14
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
  // 2026-12-10 01:2x: after a RESET press on battery power the IMU sometimes is not found (stuck bus) -> FAULT, no run.
  // While a demo auto-start is pending (boot, no run yet, motors off) keep retrying for ~30 s, then calibrate and start.
  const uint8_t maxTries = it5AutoStartPending ? 40 : MAX_IMU_RECOVERY_ATTEMPTS;
  if (imuRecoveryAttempts >= maxTries) {
    reportPending = true;
    enterFault("Automatic IMU recovery failed. Send d for details.");
    return;
  }

  ++imuRecoveryAttempts;
  wireRecoveryStatus = resetI2cBus();
  lastImuStatus = initIMU();
  if (it5AutoStartPending) {
    Serial.print("IT5: IMU recovery try "); Serial.print(imuRecoveryAttempts); Serial.print(" of "); Serial.print(maxTries);
    Serial.println(lastImuStatus == IMU_OK ? " OK -> calibrating, then the run starts" : " failed, retrying (motors off)");
  }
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
  Serial.println("IT5 full run (built on IT4) | 115200 baud, New Line");
  Serial.println("IT5: start button D22 = run | G bench start | U single U-turn test | P run log | s stop");
  Serial.println("IT5: T <s> run length (290 scored) | O L/R first shift side | Z <ms> lane shift time");
  Serial.println("IT4 bench commands (idle only):");
  Serial.println("S static encounter (ToF AVOID + Sharp) | M moving crossing (ultrasonic YIELD) | W <box width cm>");
  Serial.println("I toggle IR flicker monitor while disarmed");
  Serial.println("J stationary Sharp bench: right acquisition and rear voltage (disarmed)");
  Serial.println("H static lane check: stop and disarm after turning back");
  Serial.println("q initialize both ToF | Q right-only ToF bench | A arm after checking d");
  Serial.println("o box approach | L battery load run | y watchdog stall");
  Serial.println("c calibrate IMU | d raw D24-D29 and floor check | t fixed HIGH tape check");
  Serial.println("l bench capture (motors off) | w <right pin> <left pin> selects channels");
  Serial.println("b dry approach | k <clearance cm> | g auto push and retreat");
  Serial.println("m pause for measurement | n retreat | e <overrun cm> <cubes out>");
  Serial.println("x practice push, not counted | f <push ms> | r <retreat ms> | v <retreat power>");
  Serial.println("p results | u optional left U-turn after a passing trial | s stop");
}
