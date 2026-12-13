#pragma once
// SYSC 4805 Team Cerulean - IT5 full-system run (proposal Table 10, I5; statechart T1-T16).
// Written 2026-12-09 on the tested IT4 sketch. Everything below the state machine (IMU heading hold, pivots,
// IR/ToF E_STOP, battery, watchdog, line filter, the IT4 static-avoid phases S_BRAKE..S_TAIL) is IT4 code, reused.
//
// Flow: start button D22 (50 ms debounce, T1) -> CALIBRATE (1.5 s gyro-bias refresh + readiness, T2) -> SWEEP lane
// -> tape -> PUSH_OUT (timed push + timed reverse, T3/T4) -> U_TURN (90, 20 cm shift, 90, T5) -> SWEEP ...
//   SWEEP: fused front <= 30 cm -> AVOID (T6); ultrasonic < 60 cm closing > 5 cm/s -> YIELD (T8).
//   YIELD: clear 1 s -> SWEEP (T9); within 60 cm, |closing| <= 5 cm/s for 3 s -> AVOID (T10).
//   AVOID: drive to 30 cm, IT4 avoid-left + right-Sharp pass; Sharp clear + heading +-5 -> SWEEP (T7); tape -> PUSH_OUT (T11).
//   IR or valid ToF <= 80 mm -> E_STOP (T12, IT3 path); clear and safe 1 s -> AVOID (T13).
//   Sensor fault / battery / watchdog -> FAULT (T14); start button in FAULT -> recalibrate -> IDLE (T15).
//   Run timer 290 s from the button press -> DONE, motors disabled (T16, even during E_STOP).
// LED: one-byte state code (0-9, order below) on Serial1 TX1 = D18 -> level shifter -> Nano Every RX, resent every
// 250 ms (UT10 protocol; Nano sketch IT5_StatusNano). Every code change is also logged here with the Due time.
//
// Not measured yet (bring-up items): lane shift distance (R5, tune with U and Z), push/retreat distances (timed,
// IT2 values), sweep speed at BASE_PWM 82 (IT4 approaches measured 10.5-15.6 cm/s).

void driveStraightHold(float desiredHeading);
void driveReverseHold(float desiredHeading);
void setMotors(int leftCmd, int rightCmd);
bool runHeadingTurn(float desiredHeading);
void startPivot(unsigned long now);
float wrapAngle(float deg);
void handleBoundaryCommand(const char* line);

enum It5State : uint8_t { IT5_IDLE, IT5_CALIBRATE, IT5_SWEEP, IT5_PUSH_OUT, IT5_U_TURN, IT5_AVOID, IT5_YIELD,
                          IT5_E_STOP, IT5_FAULT, IT5_DONE, IT5_NUM_STATES };
const char* const IT5_NAMES[IT5_NUM_STATES] = { "IDLE", "CALIBRATE", "SWEEP", "PUSH_OUT", "U_TURN",
                                                "AVOID", "YIELD", "E_STOP", "FAULT", "DONE" };

enum It5Step : uint8_t {
  ST_NONE, ST_CAL, ST_LANE,
  ST_P_BRAKE, ST_P_PUSH, ST_P_SETTLE, ST_P_RETREAT, ST_P_RSETTLE,
  ST_U_TURN1, ST_U_PAUSE1, ST_U_SHIFT, ST_U_SIDE_BACK, ST_U_PAUSE2, ST_U_TURN2,
  ST_A_REALIGN, ST_A_APPROACH, ST_A_IT4, ST_A_REALIGN_END,
  ST_YIELD, ST_ESTOP
};

constexpr uint32_t IT5_RUN_MS_DEFAULT = 290000;   // R12 / T16
constexpr uint32_t IT5_CAL_MS = 1500;             // T2: 2 s max; R1: motion within 3 s of the button
constexpr uint16_t IT5_CAL_MIN_SAMPLES = 60;      // 50 Hz IMU polling -> ~75 samples in 1.5 s
constexpr uint32_t IT5_DEBOUNCE_MS = 50;          // T1
constexpr uint32_t IT5_LINK_RESEND_MS = 250;
constexpr uint32_t IT5_LANE_TIMEOUT_MS = 90000;   // 2.5 m lane at ~10 cm/s is 25 s; 90 s since 2026-12-09 20:2x (weak pack ran ~5 cm/s, run 08)
constexpr uint32_t IT5_CLEAR_MS = 1000;           // T9 and T13
constexpr uint16_t IT5_ESTOP_CLEAR_MM = 100;      // ToF clear above 100 mm (E_STOP at <= 80 mm), hysteresis
constexpr uint32_t IT5_TOF_FRESH_MS = 200;
constexpr uint32_t IT5_AVOID_APPROACH_MS = 12000;
constexpr uint32_t IT5_AVOID_LOST_MS = 1500;
constexpr uint32_t IT5_YIELD_MAX_MS = 15000;
constexpr float IT5_LANE_CM = 20.0f;              // R5
constexpr float IT5_SPEED_DEFAULT_CMS = 13.0f;    // median of 7 IT4 approach speeds at BASE_PWM 82 (2026-12-07)
constexpr float IT5_REALIGN_DEG = 3.0f;

It5State it5State = IT5_IDLE;
It5Step it5Step = ST_NONE;
bool it5Done = false, it5Single = false, it5TofAutoDone = false;
uint32_t it5StartMs = 0, it5StepMs = 0, it5RunMs = IT5_RUN_MS_DEFAULT;
int8_t it5FirstDir = -1, it5ShiftDir = -1;        // +1 = shift to the robot's left at the first U-turn. Default RIGHT since 2026-12-09 21:2x (robot starts in the bottom-left corner)
float it5HeadingBase = 0, it5LaneHeading = 0, it5NextLane = 0, it5PushHeading = 0, it5Turn1Err = 0;
bool it5PushTurnaround = false;
volatile bool it5TapePending = false;
// Lane shift drive time (R5 20 +- 2 cm), FRESH pack (firmware ~7.9 V at rest), U tests 2026-12-09:
//   2250 ms -> ~34 cm (left edge to left edge 11.5 cm + 22.6 cm width; IMU est 35.2 cm)
//   1400 ms -> ~18.6 cm (near-side wheel edge 4 cm from the start strip: 22.6 - 4; IMU est 20.5 cm)  <- default
// Earlier readings on the old pack were not taken consistently (see Evidence notes). A weaker pack drives slower,
// so re-check with U after a battery change. Z <ms> overrides; Z 0 = timed from the speed estimate.
uint32_t it5ShiftMsSet = 1100, it5ShiftDriveMs = 0;   // 1100 ms with battery-compensated drive (~22 cm/s): IMU est 18.9-23.0 cm (runs 17-18). Was 1400 at PWM 82.
float it5SpeedCms = IT5_SPEED_DEFAULT_CMS;
bool it5SpeedMeasured = false;
uint8_t it5TofRecoveries = 0;
// Battery-compensated drive power (2026-12-09 21:2x, for the Dec 10 demo). Motor speed follows duty x pack voltage.
// Runs 13/17/18 drove ~21-24 cm/s (IMU) at PWM 115 with the pack at ~6.4 V under load; a fresh pack ran 25-29 cm/s
// at 115 (over R10). During a run BASE_PWM and the retreat power are scaled by 6.4 V / measured pack average, so the
// speed, the timed lane shift (1100 ms) and the retreat stay about the same on a full or a tired pack.
constexpr float IT5_PWM_REF_V = 6.4f;
int it5PwmRef = 115, it5RetreatRef = 150;
int it5CompPwm(int ref, int lo, int hi) {
  const float v = it3PackV > 5.0f ? it3PackV : IT5_PWM_REF_V;
  return constrain((int)roundf(ref * IT5_PWM_REF_V / v), lo, hi);
}
// ---- Scenery outside the arena (Amin, 2026-12-09 run 14: wall past the far tape, table along the left side outside
// the tape). Three rules, all in SWEEP lanes only; ToF/IR E_STOP (<= 8 cm) and the tape logic are unchanged:
//  1. YIELD (T8) only for a target that closes faster than the robot itself drives (+5 cm/s) on two readings in a
//     row. A wall or table closes at the robot's own speed: that is a static object, handled by the 30 cm AVOID.
//  2. End zone: in the last ~60 cm of a lane (learned lane time per direction, else arena length / speed estimate)
//     a front target does not start AVOID; the robot slows and keeps going to the tape. If something is within
//     12 cm before the tape is seen, it turns round there (U-turn without push-out) instead of driving into it.
//  3. Edge lane (first lane, or the lane after a side tape): the ToF on the outside side is ignored unless the
//     ultrasonic or the other ToF also sees something within 60 cm.
constexpr float IT5_ARENA_LANE_CM = 230.0f, IT5_END_ZONE_CM = 60.0f, IT5_END_TURN_CM = 12.0f;
uint32_t it5LaneDriveMs = 0, it5LaneTickMs = 0, it5LearnedLaneMs[2] = {0, 0};
bool it5TurnaroundPending = false, it5LaneNoGate = false;   // 2026-12-10 run 28: lane after a turnaround starts at an unknown point
bool it5LaneInterrupted = false, it5EdgeLane = true, it5EdgeLaneNext = false, it5EndZoneLogged = false;
uint8_t it5YieldHits = 0;
// Run 23 (operator: a big scuff mark mid-lane was taken as an obstacle; robot stopped and turned): a floor return
// stays at a fixed range ahead of the moving robot, a real object gets closer at the robot's speed. A front target
// counts (AVOID T6 and the end-zone turn) only after it has closed by >= 40 % of the speed estimate for >= 250 ms.
uint32_t it5FrontSinceMs = 0, it5FrontArtifactLogMs = 0;
float it5FrontFirstCm = 0;
uint16_t it5FrontArtifacts = 0;
uint16_t it5SceneryIgnored = 0, it5ScuffRejected = 0, it5EarlyTapeIgnored = 0;
// Gyro re-zeroing while stationary (zero-velocity update). Run 18: heading drift accumulates over a run because the
// gyro bias is measured only once, in the 1.5 s CALIBRATE. In every motors-off pause (push-out settles, U-turn pauses,
// YIELD, E_STOP) after 150 ms, the Z bias follows the gyro slowly when the robot is clearly still.
uint32_t it5ZuptN = 0;
float it5BiasAtStartZ = 0.0f;
float it5DriveCmsEst() { return constrain(13.0f + (it5PwmRef - 82) * 0.27f, 5.0f, 30.0f); }   // ~22 cm/s at ref 115 (IMU), battery-compensated
uint32_t it5LineHist[2]{};
uint32_t it5CalLineN = 0, it5CalDark[2]{};
float it5CalRightSumV = 0, it5CalRightMinV = 9, it5CalRightMaxV = 0;   // 2026-12-10 01:2x auto threshold
uint32_t it5SideDarkAtMs[2]{};
uint32_t it5SingleSinceMs = 0;
uint16_t it5Lanes = 0, it5PushOuts = 0, it5Avoids = 0, it5Yields = 0, it5EStops = 0, it5SideTapes = 0, it5Faults = 0;
uint32_t it5ClearSinceMs = 0, it5StaticSinceMs = 0, it5LostSinceMs = 0;
Axes it5CalSum{}, it5CalFirst{};
uint16_t it5CalN = 0;
const char* it5CalReject = nullptr;
uint8_t it5SentCode = 255;
uint32_t it5SentMs = 0, it5CodesSent = 0;
bool it5BtnRaw = false, it5BtnStable = false;
uint32_t it5BtnEdgeMs = 0;

struct It5Event { uint32_t t; uint8_t from, to; const char* why; float val; };
constexpr uint16_t IT5_LOG_MAX = 400;
It5Event it5Log[IT5_LOG_MAX];
uint16_t it5LogN = 0, it5LogLost = 0;

bool it5Running() { return activeMode == MODE_RUN; }

// Long serial output blocks (128-byte TX buffer at 115200 baud = ~11 bytes/ms). Keep the watchdog fed while printing,
// and after a long print with the motors stopped, restart the IMU freshness window so the print is not taken as an
// IMU fault (the same 80 ms check tripped after d in the IT4 logs).
void it5AfterLongPrint() {
  watchdogReset();
  if (activePhase == PHASE_NONE) lastGoodImuUs = lastImuPollUs = micros();
}

uint32_t it5RunT(uint32_t now) { return now - it5StartMs; }

void it5PrintT(Print& out, uint32_t t) {
  out.print('+'); out.print(t / 1000); out.print('.');
  const uint32_t ms = t % 1000;
  if (ms < 100) out.print('0');
  if (ms < 10) out.print('0');
  out.print(ms); out.print(" s");
}

// ---------------- LED state code ----------------
uint8_t it5LedCode() {
  if (it5Done) return IT5_DONE;   // R12: after DONE the motors stay off; a later fault is logged but the LED stays white
  if (activeMode == MODE_FAULT || activeMode == MODE_IMU_RECOVERY) return IT5_FAULT;
  if (activeMode == MODE_RUN) return it5State;
  if (it5Done) return IT5_DONE;
  if (activeMode == MODE_CALIBRATING) return IT5_CALIBRATE;   // boot IMU calibration (pulsing blue)
  return IT5_IDLE;
}

void it5LinkService() {
  const uint8_t code = it5LedCode();
  const uint32_t now = millis();
  if (code != it5SentCode) {
    Serial1.write(code);
    it5SentCode = code;
    it5SentMs = now;
    ++it5CodesSent;
    Serial.print("LED code "); Serial.print(code); Serial.print(' '); Serial.print(IT5_NAMES[code]);
    Serial.print(" sent | Due ms "); Serial.print(now);
    if (activeMode == MODE_RUN || it5Done) { Serial.print(" | run "); it5PrintT(Serial, it5RunT(now)); }
    Serial.println();
  } else if (now - it5SentMs >= IT5_LINK_RESEND_MS) {
    Serial1.write(code);
    it5SentMs = now;
  }
}

// ---------------- State changes and event log ----------------
void it5LogEvent(uint8_t from, uint8_t to, const char* why, float val) {
  const uint32_t now = millis();
  if (it5LogN < IT5_LOG_MAX) it5Log[it5LogN++] = {it5RunT(now), from, to, why, val};
  else ++it5LogLost;
  Serial.print("[IT5 "); it5PrintT(Serial, it5RunT(now)); Serial.print("] ");
  Serial.print(IT5_NAMES[from]); Serial.print(" -> "); Serial.print(IT5_NAMES[to]);
  Serial.print(" | "); Serial.print(why);
  if (!isnan(val)) { Serial.print(" | "); Serial.print(val, 2); }
  Serial.print(" | hdg "); Serial.print(currentHeading - it5HeadingBase, 1);
  Serial.print(" | batt "); Serial.println(it3PackV, 2);
}

void it5SetState(It5State to, const char* why, float val = NAN) {
  it5LogEvent(it5State, to, why, val);
  it5State = to;
  it5LinkService();   // send the new code in the same loop pass (R8: LED within 50 ms)
}

void it5SetStep(It5Step step) {
  it5Step = step;
  it5StepMs = millis();
  activePhase = PHASE_RUN;
}

// ---------------- Summary ----------------
void it5PrintSummary(Print& out) {
  out.print("IT5 summary | "); out.print(it5Single ? "single U-turn test" : "full run");
  out.print(" | run length setting "); out.print(it5RunMs / 1000); out.print(" s");
  out.print(" | lanes "); out.print(it5Lanes); out.print(" | push-outs "); out.print(it5PushOuts);
  out.print(" | side tapes "); out.print(it5SideTapes); out.print(" | AVOID "); out.print(it5Avoids);
  out.print(" | YIELD "); out.print(it5Yields); out.print(" | E_STOP "); out.print(it5EStops); out.print(" (ToF recoveries "); out.print(it5TofRecoveries); out.print(")");
  out.print(" | FAULT "); out.print(it5Faults);
  out.print(" | min battery during motion "); out.print(it3MotionMinV, 2); out.print(" V");
  out.print(" | LED codes sent "); out.print(it5CodesSent);
  out.print(" | speed for timing "); out.print(it5SpeedCms, 1); out.print(it5SpeedMeasured ? " cm/s measured" : " cm/s default");
  out.println(" | cubes, penalties, contacts: operator to record");
}

void it5PrintLog(Print& out) {
  out.print("IT5 event log | "); out.print(it5LogN); out.print(" events");
  if (it5LogLost) { out.print(" | "); out.print(it5LogLost); out.print(" not stored (log full)"); }
  out.println();
  for (uint16_t i = 0; i < it5LogN; ++i) {
    watchdogReset();
    const It5Event& e = it5Log[i];
    it5PrintT(out, e.t); out.print(' '); out.print(IT5_NAMES[e.from]); out.print(" -> "); out.print(IT5_NAMES[e.to]);
    out.print(" | "); out.print(e.why);
    if (!isnan(e.val)) { out.print(" | "); out.print(e.val, 2); }
    out.println();
  }
  it5PrintSummary(out);
  it5AfterLongPrint();
}

// ---------------- Run end paths ----------------
void it5EndRun(It5State endState, const char* why) {
  stopMotors();
  BASE_PWM = 82; retreatPwm = 150;   // IT4 bench defaults outside a run
  it3Enabled = false;
  const uint32_t now = millis();
  it5SetState(endState, why, NAN);
  activeMode = MODE_IDLE;
  activePhase = PHASE_NONE;
  it5Step = ST_NONE;
  reportPending = false;
  it5Done = endState == IT5_DONE;
  if (it5Done) {
    // First IT5 run (18:47): the right ToF faulted 0.13 s after DONE and the LED left white. The ToF is not needed
    // with the motors disabled, so stop polling it. Starting a new run re-initializes it (q).
    it3TofPollingMask = 0;
    it3TofInitialized = false;
  }
  Serial.print("IT5 run ended | PWM commanded off at run "); it5PrintT(Serial, it5RunT(now));
  Serial.print(" | Due ms "); Serial.println(now);
  it5PrintLog(Serial);
}

// Called from haltForIssue() before the mode changes to FAULT (T14).
void it5OnFault(const char* msg) {
  ++it5Faults;
  it5SetStep(ST_NONE);
  it5LogEvent(it5State, IT5_FAULT, msg, NAN);
  it5State = IT5_FAULT;
  Serial.println("IT5: run stopped in FAULT. Motors disabled. Send d, fix the cause, then press start or send c.");
}

// Called from it3Halt() for IR / ToF <= 80 mm (T12). Returns true when the run takes the E_STOP.
// ToF fault recovery during a run (motors already stopped by it3Halt). The E_STOP step re-initializes both ToF,
// then needs 1 s clear and safe before AVOID (T13), the same recovery path as an obstacle E_STOP.
constexpr uint8_t IT5_TOF_RECOVERY_MAX = 12, IT5_TOF_REINIT_TRIES = 3;   // 2026-12-10 run 36: 5 -> 12 (dropouts ~every 45 s on a sagging pack)
uint8_t it5TofReinitTries = 0;
bool it5TofReinitPending = false;
uint32_t it5TofReinitAtMs = 0;
bool it5HandleEStop(const char* reason);
// 2026-12-10 (run 26): a ToF dropout is not an obstacle. If it happened mid-lane, the robot resumes the same lane
// after the re-init instead of entering AVOID (which swerved on an ultrasonic floor echo). Other states keep T13.
bool it5TofStopInLane = false;
// 2026-12-10 runs 28/30: a ToF dropout mid U-turn went to AVOID and the robot ended at the side tape / a short shift.
// Now the U-turn resumes: during turn 1 or the shift it restarts turn 1 + the full shift; during turn 2 it finishes turn 2.
uint8_t it5TofStopUStep = 0;   // 0 = none, 1 = turn 1/shift, 2 = turn 2
float it5ShiftTarget = 0.0f;
bool it5ShiftExtended = false;
bool it5HandleTofFault(const char* reason) {
  if (!it5Running() || it5TofRecoveries >= IT5_TOF_RECOVERY_MAX) return false;
  it5TofStopInLane = it5State == IT5_SWEEP && it5Step == ST_LANE;
  it5TofStopUStep = it5State != IT5_U_TURN ? 0 : (it5Step == ST_U_TURN2 ? 2 : (it5Step == ST_U_TURN1 || it5Step == ST_U_PAUSE1 || it5Step == ST_U_SHIFT || it5Step == ST_U_PAUSE2) ? 1 : 0);
  ++it5TofRecoveries;
  it5TofReinitPending = true;
  it5TofReinitTries = 0;
  it5TofReinitAtMs = millis() + 200;
  return it5HandleEStop(reason);
}

bool it5HandleEStop(const char* reason) {
  if (!it5Running()) return false;
  if (!it5TofReinitPending) { it5TofStopInLane = false; it5TofStopUStep = 0; }   // a real obstacle stop always goes to AVOID (T13)
  ++it5EStops;
  if (it5State == IT5_U_TURN) it5LaneHeading = it5NextLane;   // resume toward the next lane after recovery
  it5SetStep(ST_ESTOP);
  it5ClearSinceMs = 0;
  it5SetState(IT5_E_STOP, reason);
  return true;
}

// ---------------- Transitions ----------------
void it5EnterSweep(const char* why, float val = NAN) {
  targetHeading = it5LaneHeading;
  it5TapePending = false;
  it4TrackReset();
  it4NewUs = false;
  it5LaneTickMs = 0;
  it5FrontSinceMs = 0;
  it5YieldHits = 0;
  it5SetStep(ST_LANE);
  it5SetState(IT5_SWEEP, why, val);
}

void it5EnterAvoid(const char* why) {
  ++it5Avoids;
  it5LaneInterrupted = true;
  it5TapePending = false;
  it4TrackReset();
  it4NewUs = false;
  it5LostSinceMs = 0;
  startHeading = it5LaneHeading;   // IT4 avoid phases steer relative to startHeading
  // Reset the IT4 static-avoid bookkeeping exactly as the IT4 S trial did.
  it4FirstSeenCm = it4TriggerCm = 0;
  it4SharpMin = 99; it4SharpMax = 0;
  it4SharpHitWindow = 0; it4SharpMiss = 0;
  it4WinSamples = it4WinPresent = 0;
  it4ClearTravel = it4EngageTravel = 0;
  it4PendN = 0;
  it4SharpEngaged = it4SharpPassed = false;
  it4NearContact = false;
  it4StopAtLane = false;
  it4TraceN = it4TraceSkip = it4TraceEngageIdx = it4TracePassIdx = 0;
  it5SetState(IT5_AVOID, why);
  if (fabsf(wrapAngle(currentHeading - it5LaneHeading)) > IT5_REALIGN_DEG) {
    targetHeading = it5LaneHeading;
    it5SetStep(ST_A_REALIGN);
    startPivot(millis());
  } else {
    targetHeading = it5LaneHeading;
    it5SetStep(ST_A_APPROACH);
  }
}

void it5EnterYield(float closing) {
  ++it5Yields;
  stopMotors();
  it5ClearSinceMs = it5StaticSinceMs = 0;
  it5SetStep(ST_YIELD);
  it5SetState(IT5_YIELD, "ultrasonic < 60 cm closing > 5 cm/s (T8)", closing);
  // IT5 2026-12-09: log what the ultrasonic saw (run 14 had 3 unexplained YIELDs; distances were not logged).
  Serial.print("YIELD detail | ultrasonic window cm:");
  for (uint8_t k = 0; k < it4WinN; ++k) { Serial.print(' '); Serial.print(it4WinCm[(it4WinHead + IT4_WIN - it4WinN + k) % IT4_WIN], 1); }
  Serial.print(" | ToF L/R mm "); Serial.print(it3TofMm[0]); Serial.print('/'); Serial.println(it3TofMm[1]);
}

void it5StartPushOut(bool turnaround, float heading, const char* why) {
  stopMotors();
  ++it5PushOuts;
  it5PushHeading = heading;
  it5PushTurnaround = turnaround;
  it5TapePending = false;
  it5SetStep(ST_P_BRAKE);
  it5SetState(IT5_PUSH_OUT, why);
}

float it5ShiftMsNow() {
  if (it5ShiftMsSet) return it5ShiftMsSet;
  // IT4 timing convention: the timed command is scaled by IT4_SIDESTEP_TIMING_SCALE plus acceleration time.
  return roundf(IT5_LANE_CM * IT4_SIDESTEP_TIMING_SCALE / it5SpeedCms * 1000.0f) + IT4_ACCEL_EXTRA_MS;
}

void it5StartUTurn(const char* why) {
  const float shiftWorld = it5HeadingBase + 90.0f * it5ShiftDir;
  const float shiftTarget = it5LaneHeading + wrapAngle(shiftWorld - it5LaneHeading);
  it5NextLane = 2.0f * shiftTarget - it5LaneHeading;
  targetHeading = shiftTarget;
  it5ShiftTarget = shiftTarget;
  it5SetStep(ST_U_TURN1);
  startPivot(millis());
  it5SetState(IT5_U_TURN, why);
}

// After a T11 push-out with the robot turned sideways: turn the rest of the way round onto the opposite lane.
void it5StartTurnaround(const char* why) {
  it5TurnaroundPending = true;
  const float a = it5LaneHeading + 180.0f, b = it5LaneHeading - 180.0f;
  it5NextLane = fabsf(a - currentHeading) <= fabsf(b - currentHeading) ? a : b;
  targetHeading = it5NextLane;
  it5SetStep(ST_U_TURN2);
  startPivot(millis());
  it5SetState(IT5_U_TURN, why);
}

// ---------------- Start ----------------
// Box rule shared by every way into a lane AVOID (direct T6, and YIELD -> AVOID, run 34b).
// AVOID always detours LEFT. U-turn at the box instead when the open side is on the robot's right (run 29) or only the
// left ToF sees the box (runs 31, 34b). Robot must still be on the lane heading.
bool it5BoxUTurnInstead(float distCm, const char* src) {
  const float rel = wrapAngle(it5HeadingBase + 90.0f * it5ShiftDir - it5LaneHeading);
  const bool boxOnLeft = it3TofMm[0] && (!it3TofMm[1] || it3TofMm[1] > it3TofMm[0] + 150);
  if (!(rel < 0 || boxOnLeft)) return false;
  ++it5Avoids;
  it5LaneInterrupted = true;
  Serial.print("IT5 box | "); Serial.print(distCm, 1); Serial.print(" cm from "); Serial.print(src);
  Serial.print(" | ToF L/R mm "); Serial.print(it3TofMm[0]); Serial.print('/'); Serial.print(it3TofMm[1]);
  Serial.println(boxOnLeft ? " | box on the LEFT (left ToF only): a left detour would hit it: U-turn at the box"
                           : " | open side is on the right, a left detour would head to the edge: U-turn at the box");
  it5TurnaroundPending = true;   // run 32: the next lane starts mid-arena; no early-tape gate for it
  it5StartUTurn("box ahead, U-turn toward the open side instead of a left AVOID");
  return true;
}

bool it5ImuFresh() {
  return imuCalibrated && lastImuStatus == IMU_OK && micros() - lastGoodImuUs <= IMU_MAX_GAP_US;
}

void it5Begin(uint32_t startMs, bool single, const char* source) {
  if (activeMode != MODE_IDLE || benchCaptureActive) { Serial.println("IT5: start ignored, not idle."); return; }
  if (!it5ImuFresh()) { Serial.println("IT5: start refused, IMU not calibrated or not fresh (wait for calibration or send c)."); return; }
  // 2026-12-09 (operator): reset both ToFs at the start of every run (the right ToF needs a fresh init after
  // idling/handling). Up to 3 tries; motors are off here, so the blocking init is safe.
  if (!single) {
    for (uint8_t t = 1; t <= 3; ++t) {
      Serial.print("IT5: ToF reset before the run, try "); Serial.println(t);
      handleBoundaryCommand("q");
      if (it3TofInitialized) break;
    }
  } else if (!it3TofInitialized) {
    handleBoundaryCommand("q");
  }
  if (!it3TofInitialized) { Serial.println("IT5: start refused, ToF initialization failed 3 times (power-cycle the robot)."); return; }
  if (single && !it3SafetyInputsReady()) { Serial.println("IT5: U test refused, safety inputs not ready (send d)."); return; }

  it5Done = false;
  it5Single = single;
  it5StartMs = startMs;
  it5LogN = it5LogLost = 0;
  it5Lanes = it5PushOuts = it5Avoids = it5Yields = it5EStops = it5SideTapes = it5Faults = 0;
  it5TofRecoveries = 0; it5TofReinitPending = false;
  headingIntegral = 0.0f; headingIntegralUs = 0;
  it5LaneDriveMs = it5LaneTickMs = 0; it5LearnedLaneMs[0] = it5LearnedLaneMs[1] = 0; it5LaneInterrupted = false; it5TurnaroundPending = it5LaneNoGate = false;
  it5EdgeLane = true; it5EdgeLaneNext = false; it5EndZoneLogged = false; it5YieldHits = 0; it5SceneryIgnored = 0; it5ScuffRejected = 0;
  it5EarlyTapeIgnored = 0; it5ZuptN = 0; it5BiasAtStartZ = gyroBias.z;
  TURN_TOL_DEG = 1.0f;   // run 18: every U-turn stopped 1.1-1.4 deg short at the 1.5 deg tolerance (timeout inside +-3 deg is accepted)
  it5LineHist[0] = it5LineHist[1] = 0; it5CalLineN = it5CalDark[0] = it5CalDark[1] = 0; it5CalRightSumV = 0; it5CalRightMinV = 9; it5CalRightMaxV = 0; it5SideDarkAtMs[0] = it5SideDarkAtMs[1] = 0; it5SingleSinceMs = 0;
  it5ShiftDir = it5FirstDir;
  it5TapePending = false;
  it3MotionMinV = it3PackV;
  reportPending = true;
  maxAbsDrift = 0;
  it5State = IT5_IDLE;
  activeMode = MODE_RUN;

  Serial.print("IT5 START | "); Serial.print(source);
  Serial.print(" | run "); Serial.print(it5RunMs / 1000); Serial.print(" s | first shift ");
  Serial.print(it5FirstDir > 0 ? "left" : "right");
  Serial.print(" | push "); Serial.print(pushMs); Serial.print(" ms @"); Serial.print(PUSH_PWM);
  Serial.print(" | retreat "); Serial.print(retreatMs); Serial.print(" ms @"); Serial.print(retreatPwm);
  Serial.print(" | lane shift "); Serial.print(it5ShiftMsNow(), 0); Serial.print(it5ShiftMsSet ? " ms (set)" : " ms (from speed)");
  Serial.print(" | drive power ref "); Serial.print(it5PwmRef); Serial.print(" @6.4 V -> now "); Serial.print(it5CompPwm(it5PwmRef, 70, 125));
  Serial.print(" | box "); Serial.print(it4BoxWidthCm, 1); Serial.print('x'); Serial.print(it4BoxLenCm, 1);
  Serial.print(" cm | battery "); Serial.print(it3PackV, 2); Serial.print(" V | Due ms "); Serial.println(startMs);
  if (it3LowBattV < 6.6f) {
    Serial.print("R17 TEST-ONLY LIMIT: low-battery cut-off "); Serial.print(it3LowBattV, 2);
    Serial.println(" V (not 6.6 V). This run is NOT R17-compliant.");
  }

  if (single) {
    if (!it3ArmMotion()) { activeMode = MODE_IDLE; Serial.println("IT5: arm blocked."); return; }
    it5HeadingBase = it5LaneHeading = currentHeading;
    it5StartUTurn("U test: single U-turn");
    return;
  }
  it5CalSum = {}; it5CalN = 0; it5CalReject = nullptr;
  it5SetStep(ST_CAL);
  it5SetState(IT5_CALIBRATE, "start accepted (T1)");
}

// IMU hook: raw samples while in CALIBRATE.
void it5OnImuSample(const Axes& gyro, const Axes& accel) {
  if (!it5Running()) return;
  if (it5Step != ST_CAL) {
    const bool pause = it5Step == ST_P_SETTLE || it5Step == ST_P_RSETTLE || it5Step == ST_U_PAUSE1 ||
                       it5Step == ST_U_PAUSE2 || it5Step == ST_ESTOP || it5Step == ST_YIELD;
    if (pause && millis() - it5StepMs >= 150) {
      const float dz = gyro.z - gyroBias.z, g = magnitude(accel);
      if (fabsf(dz) < 1.0f && g > 0.95f && g < 1.05f) {
        gyroBias.z += 0.02f * dz; ++it5ZuptN;
        // Run 24: the correction walked to +145 mdps over 11 lanes and two late lanes looked short. The IMU cannot check
        // its own bias, so keep the re-zero within +-50 mdps of the CALIBRATE value (still ~0.5 deg/lane of correction).
        const float lim = 0.05f;
        if (gyroBias.z > it5BiasAtStartZ + lim) gyroBias.z = it5BiasAtStartZ + lim;
        if (gyroBias.z < it5BiasAtStartZ - lim) gyroBias.z = it5BiasAtStartZ - lim;
      }
    }
    return;
  }
  if (it5CalN == 0) it5CalFirst = gyro;
  const float g = magnitude(accel);
  if (!it5CalReject) {
    if (g < 0.85f || g > 1.15f) it5CalReject = "CALIBRATE: robot moved (acceleration)";
    else if (magnitude(minus(gyro, it5CalFirst)) > 3.0f) it5CalReject = "CALIBRATE: robot moved (gyro)";
  }
  add(it5CalSum, gyro);
  ++it5CalN;
}

// Line hook, every 1 ms line sample during a run. Dry run 3 (2026-12-09): grey specks on the white ceramic floor still
// passed the 35 ms per-sensor filter on ONE sensor. Real tape reaches both front sensors almost together, so tape
// counts at once when both left and right are confirmed, or after one side alone has been confirmed for 150 ms.
constexpr uint32_t IT5_SINGLE_SIDE_MS = 150;   // back to 150 ms with the majority filter (400 ms made a one-side tape crossing impossible)
// IT5 2026-12-09 20:3x "mostly dark" filter: a side is dark when >= 11 of its last 16 samples (~40 ms at ~395
// samples/s) are dark, so a flickering sensor (right D25: 18-26 short dark blips/s on white, run 12) still counts
// on tape while isolated specks do not. Tape = both sides dark within 300 ms of each other, or one side for 150 ms.
constexpr uint8_t IT5_HIST_DARK_MIN = 16;   // 2026-12-10: of the last 24 samples (~43 ms at ~370/s, ~9 mm at 20 cm/s); was 11/16. Floor spots seen <= 18 ms.
constexpr uint32_t IT5_PAIR_MS = 300;
uint8_t it5MajorityMask(uint8_t activeHigh) {
  // Right line sensor disabled (no right pin enabled): the left reading stands for both sides, so the two-sensor
  // tape rules still work; scuff rejection then relies on the 11/16 majority filter and the early-tape gate.
  const bool leftDark = (activeHigh & LEFT_LINE_PINS) != 0;
  const bool rightOff = (enabledLinePins & RIGHT_LINE_PINS) == 0;
  const bool dark[2] = {leftDark, rightOff ? leftDark : (activeHigh & RIGHT_LINE_PINS) != 0};
  if (it5Step == ST_CAL) {
    ++it5CalLineN; if (dark[0]) ++it5CalDark[0]; if (dark[1]) ++it5CalDark[1];
    it5CalRightSumV += lineRightLastV;
    if (lineRightLastV < it5CalRightMinV) it5CalRightMinV = lineRightLastV;
    if (lineRightLastV > it5CalRightMaxV) it5CalRightMaxV = lineRightLastV;
  }
  uint8_t mask = 0;
  for (uint8_t s = 0; s < 2; ++s) {
    it5LineHist[s] = ((it5LineHist[s] << 1) | (dark[s] ? 1u : 0u)) & 0x00FFFFFFu;   // last 24 samples
    if (__builtin_popcount(it5LineHist[s]) >= IT5_HIST_DARK_MIN) mask |= s == 0 ? 0x01 : 0x02;
  }
  return mask;
}
uint8_t it5TapeMaskSeen = 0;
void it5OnTape();
// Line diagnostics during a run (dry run 4 crossed the near tape without a detection): count dark pulses on each
// side that ended before the LINE_TAPE_SAMPLES filter confirmed them, and one-sided detections shorter than 150 ms.
uint16_t it5DarkRejected[2]{}, it5DarkRejectedMax[2]{}, it5SingleRejected = 0;
uint32_t it5DarkSinceMs[2]{}, it5LineSamplesAtReport = 0;
uint32_t it5SingleRejectedMaxMs = 0, it5LineReportMs = 0;
void it5LineDebug(uint8_t activeHigh) {
  const bool dark[2] = {(activeHigh & LEFT_LINE_PINS) != 0, (activeHigh & RIGHT_LINE_PINS) != 0};
  const uint32_t now = millis();
  for (uint8_t s = 0; s < 2; ++s) {
    if (dark[s]) { if (!it5DarkSinceMs[s]) it5DarkSinceMs[s] = now ? now : 1; continue; }
    if (it5DarkSinceMs[s]) {
      const uint32_t len = now - it5DarkSinceMs[s];
      if (len < LINE_TAPE_SAMPLES) {
        ++it5DarkRejected[s];
        if (len > it5DarkRejectedMax[s]) it5DarkRejectedMax[s] = len;
      }
    }
    it5DarkSinceMs[s] = 0;
  }
  if (now - it5LineReportMs < 1000) return;
  it5LineReportMs = now;
  const uint32_t rate = lineSampleCount - it5LineSamplesAtReport;
  it5LineSamplesAtReport = lineSampleCount;
  Serial.print("line | samples/s "); Serial.print(rate); Serial.print(" | one-side marks ignored in lane (run) "); Serial.print(it5ScuffRejected);
  if (!it5DarkRejected[0] && !it5DarkRejected[1] && !it5SingleRejected) { Serial.println(); return; }
  Serial.print(" | short dark pulses (< "); Serial.print(LINE_TAPE_SAMPLES); Serial.print(" ms) left D29 ");
  Serial.print(it5DarkRejected[0]); Serial.print(" (max "); Serial.print(it5DarkRejectedMax[0]);
  Serial.print(" ms) right "); Serial.print(it5DarkRejected[1]); Serial.print(" (max "); Serial.print(it5DarkRejectedMax[1]);
  Serial.print(" ms) | one-sided < 400 ms "); Serial.print(it5SingleRejected); Serial.print(" (max ");
  Serial.print(it5SingleRejectedMaxMs); Serial.println(" ms)");
  it5DarkRejected[0] = it5DarkRejected[1] = it5DarkRejectedMax[0] = it5DarkRejectedMax[1] = 0;
  it5SingleRejected = 0; it5SingleRejectedMaxMs = 0;
}

void it5OnLine(uint8_t mask) {
  {
    const uint32_t t = millis();
    if (mask & 0x01) it5SideDarkAtMs[0] = t ? t : 1;
    if (mask & 0x02) it5SideDarkAtMs[1] = t ? t : 1;
    if (mask && it5SideDarkAtMs[0] && it5SideDarkAtMs[1] &&
        t - it5SideDarkAtMs[0] <= IT5_PAIR_MS && t - it5SideDarkAtMs[1] <= IT5_PAIR_MS) {
      mask = BOTH_LINES;   // both sides saw tape within 300 ms (angled crossing)
    }
  }
  if (!mask) {
    if (it5SingleSinceMs) {
      ++it5SingleRejected;
      const uint32_t held = millis() - it5SingleSinceMs;
      if (held > it5SingleRejectedMaxMs) it5SingleRejectedMaxMs = held;
    }
    it5SingleSinceMs = 0;
    return;
  }
  const uint32_t now = millis();
  if (it5TapePending) return;   // already stopping for tape
  if (mask != BOTH_LINES) {
    // IT5 2026-12-09 21:0x: scuff marks on the arena floor (run 16: two false right-only tapes). The end tape crosses
    // the lane, so in a SWEEP lane both sensors must see it within 300 ms; one sensor alone counts only during the
    // lane shift and AVOID, where the robot can meet a side tape running alongside it.
    // Run 17: a scuff during the lane shift was taken as side tape. The shift drives straight at the side tape, so it
    // crosses both sensors there too.
    if ((it5State == IT5_SWEEP && it5Step == ST_LANE) || (it5State == IT5_U_TURN && it5Step == ST_U_SHIFT)) {
      if (!it5SingleSinceMs) { it5SingleSinceMs = now; ++it5ScuffRejected; }
      // 2026-12-10 run 27b: at the end of a lane one sensor saw the far tape for 841 ms and the other never did; the
      // robot crossed the tape. Past 90 % of the learned lane, one sensor dark for >= 250 ms is the end tape.
      const uint32_t learnedL = it5LearnedLaneMs[0] > it5LearnedLaneMs[1] ? it5LearnedLaneMs[0] : it5LearnedLaneMs[1];
      // 01:2x demo start: lane 1 has no learned length, so a left-only far tape was ignored and the robot crossed it.
      // Lane 1: one sensor dark >= 250 ms after 8 s of driving (lanes take ~13 s) is the end tape.
      const bool laneEnd = it5State == IT5_SWEEP && (learnedL ? it5LaneDriveMs >= learnedL * 9 / 10 : it5LaneDriveMs >= 8000);
      // Run 28: the robot crossed the LEFT side tape during a lane shift with one sensor dark (up to 132 ms, right A2
      // missed it) and drove the last lane outside. In a shift, one sensor dark >= 100 ms is the side tape.
      const bool shiftSide = it5State == IT5_U_TURN && it5Step == ST_U_SHIFT && now - it5SingleSinceMs >= 100;
      if (shiftSide) {
        Serial.print("IT5 tape | one sensor only during the lane shift ("); Serial.print(now - it5SingleSinceMs);
        Serial.println(" ms dark): accepted as side tape");
      } else if (!(laneEnd && now - it5SingleSinceMs >= 250)) return;
      else {
      Serial.print("IT5 tape | one sensor only at the lane end ("); Serial.print(now - it5SingleSinceMs);
      Serial.print(" ms dark, lane drive "); Serial.print(it5LaneDriveMs); Serial.print(" of "); Serial.print(learnedL);
      Serial.println(" ms): accepted as the end tape");
      }
    } else {
    if (!it5SingleSinceMs) it5SingleSinceMs = now;
    if (now - it5SingleSinceMs < IT5_SINGLE_SIDE_MS) return;
    }
  }
  it5SingleSinceMs = 0;
  // Run 18 (operator: no tape mid-arena, many scuffs and small black spots): a lane ended after ~4.9 s on BOTH sensors
  // when lanes take ~13 s. End tape cannot come early in a lane: before 60 % of the learned lane drive time (either
  // direction), or before ~115 cm by the speed estimate on the first lane, tape in a SWEEP lane is ignored.
  if (it5State == IT5_SWEEP && it5Step == ST_LANE && !it5LaneNoGate) {
    const uint32_t learned = it5LearnedLaneMs[0] > it5LearnedLaneMs[1] ? it5LearnedLaneMs[0] : it5LearnedLaneMs[1];
    const bool early = learned ? it5LaneDriveMs < learned * 3 / 4   // 2026-12-10: 60 -> 75 % (run 25 lane 5 turned at ~75 %)
                               : it5LaneDriveMs * it5DriveCmsEst() * 0.001f < IT5_ARENA_LANE_CM * 0.5f;
    // Run 32: the gate ignored the real far tape (robot position unknown after a box U-turn) and only the wall stopped it.
    // Something within 50 cm ahead on a ToF (the wall past the tape, or a box) means this dark line is taken as tape.
    const bool wallAhead = (it3TofMm[0] && it3TofMm[0] <= 500) || (it3TofMm[1] && it3TofMm[1] <= 500);
    if (early && wallAhead) {
      Serial.print("IT5 tape | early in the lane but a ToF sees "); Serial.print(it3TofMm[0]); Serial.print('/');
      Serial.print(it3TofMm[1]); Serial.println(" mm ahead: accepted as tape (wall/box past the line)");
    }
    if (early && !wallAhead) {
      if (it5EarlyTapeIgnored++ % 10 == 0) {
        Serial.print("IT5 tape ignored | too early in the lane (drive "); Serial.print(it5LaneDriveMs);
        Serial.print(" ms, learned "); Serial.print(learned); Serial.println(" ms): floor mark");
      }
      return;
    }
  }
  it5TapeMaskSeen = mask;
  it5OnTape();
}

void it5OnTape() {
  if (it5TapePending) return;
  const bool sweep = it5State == IT5_SWEEP && it5Step == ST_LANE;
  const bool avoid = it5State == IT5_AVOID &&
      (it5Step == ST_A_APPROACH || (it5Step == ST_A_IT4 &&
       (activePhase == PHASE_S_OFFSET || activePhase == PHASE_S_ALONG || activePhase == PHASE_S_TAIL)));
  const bool shift = it5State == IT5_U_TURN && it5Step == ST_U_SHIFT;
  if (!sweep && !avoid && !shift) return;
  stopMotors();
  it5TapePending = true;
  Serial.print("IT5 tape | ");
  Serial.println(it5TapeMaskSeen == BOTH_LINES ? "both sensors" : it5TapeMaskSeen & 0x01 ? "left D29 only (150 ms)" : "right only (150 ms)");
}

// ---------------- Per-loop service (button, timer, link) ----------------
void it5OnButton(uint32_t edgeMs) {
  if (it5Running()) return;
  if (it5Done) { Serial.println("IT5: DONE, motors stay off. Send c (or press RESET) for a new run."); return; }
  if (activeMode == MODE_FAULT) {
    if (it3BatteryLock) { Serial.println("IT5: battery lock, needs >= 6.7 V average and another press."); return; }
    Serial.println("IT5: start button in FAULT (T15): recalibrating, then IDLE.");
    handleBoundaryCommand("c");
    return;
  }
  if (activeMode == MODE_IDLE) it5Begin(edgeMs, false, "start button D22");
  else Serial.println("IT5: busy (calibrating), start ignored.");
}

void it5Setup() {
  Serial1.begin(115200);
  SerialUSB.begin(115200);
  it5BtnRaw = it5BtnStable = digitalRead(IT3_START) == LOW;   // a button held at boot is not a press
  it5LinkService();
}

void it5Service() {
  const uint32_t now = millis();
  if (it5Running()) {
    BASE_PWM = it5CompPwm(it5PwmRef, 70, 125);
    retreatPwm = it5CompPwm(it5RetreatRef, 100, 170);
  }
  const bool down = digitalRead(IT3_START) == LOW;
  if (down != it5BtnRaw) {
    it5BtnRaw = down;
    it5BtnEdgeMs = now;
  } else if (down != it5BtnStable && now - it5BtnEdgeMs >= IT5_DEBOUNCE_MS) {
    it5BtnStable = down;
    if (down) it5OnButton(it5BtnEdgeMs);
  }

  if (it5Running() && !it5Single && it5RunT(now) >= it5RunMs) it5EndRun(IT5_DONE, "run timer reached (T16)");

  if (activeMode == MODE_IDLE && imuCalibrated && !it3TofInitialized && !it5TofAutoDone) {
    it5TofAutoDone = true;
    Serial.println("IT5: boot calibration done, initializing ToF (q).");
    handleBoundaryCommand("q");
  }

  // Native USB port: send P after the run to read the log without resetting the Due.
  while (SerialUSB.available()) {
    if (SerialUSB.read() == 'P') it5PrintLog(SerialUSB);
  }

  it5LinkService();
}

bool it5Moving() {
  if (!it5Running()) return activePhase != PHASE_NONE;
  return it5State != IT5_CALIBRATE && it5State != IT5_E_STOP;
}

// ---------------- Run controller. Returns false to let the IT4 avoid phases run. ----------------
bool it5Update(uint32_t now) {
  const uint32_t el = now - it5StepMs;

  // Tape while avoiding (T11), including inside the IT4 phases.
  if (it5State == IT5_AVOID && it5TapePending) {
    const bool sideways = fabsf(wrapAngle(currentHeading - it5LaneHeading)) > 45.0f;
    it5StartPushOut(sideways, sideways ? targetHeading : it5LaneHeading, "tape during AVOID (T11)");
    return true;
  }

  switch (it5Step) {
    case ST_CAL: {
      if (el < IT5_CAL_MS) return true;
      const char* reason = it5CalReject;
      if (!reason && it5CalN < IT5_CAL_MIN_SAMPLES) reason = "CALIBRATE: too few IMU samples";
      // Run 20: right D25 flickered dark on a floor mark at the start and the instantaneous check faulted. Use the
      // same majority filter as the lanes: a side counts as on tape only if >= 11 of its last 16 samples are dark.
      // Run 21: right D25 flickers on the floor (26 dark blips/s standing still), so even the 16-sample majority
      // tripped. Tape at the start means a side dark for more than half of the whole 1.5 s CALIBRATE window.
      // 2026-12-10: a right sensor that reads dark through CALIBRATE (mounted ~1 cm high, run 25) is switched off for
      // this run and the left sensor stands for both (see it5MajorityMask) instead of a FAULT. Left dark still faults.
      // 2026-12-10 01:2x: the right A2 floor level drifts with battery/light (white 2.09 V at 01:25 vs 2.39-2.47 V at
      // 00:50; tape sits ~0.25-0.31 V above white) and the fixed 2.58 V missed the tape on the demo start. Set the
      // threshold from this run's floor: max(avg + 0.13 V, max + 0.05 V). A noisy floor (spread > 0.25 V) -> right off.
      bool rightAuto = false;
      if (lineRightThrV > 0 && it5CalLineN >= 20 && (enabledLinePins & RIGHT_LINE_PINS)) {
        const float avg = it5CalRightSumV / it5CalLineN;
        if (it5CalRightMaxV - it5CalRightMinV > 0.25f) {
          enabledLinePins &= (uint8_t)~RIGHT_LINE_PINS;
          Serial.println("CALIBRATE line | right A2 floor reading too noisy: right line sensor OFF for this run, left only");
        } else {
          lineRightThrV = max(avg + 0.13f, it5CalRightMaxV + 0.05f);
          rightAuto = true;
        }
        Serial.print("CALIBRATE line | right A2 floor min/avg/max "); Serial.print(it5CalRightMinV, 3); Serial.print('/');
        Serial.print(avg, 3); Serial.print('/'); Serial.print(it5CalRightMaxV, 3); Serial.print(" V -> threshold ");
        Serial.print(lineRightThrV, 3); Serial.println(" V");
      }
      if (!rightAuto && !reason && it5CalLineN && it5CalDark[1] * 2 > it5CalLineN && it5CalDark[0] * 2 <= it5CalLineN &&
          (enabledLinePins & RIGHT_LINE_PINS)) {
        enabledLinePins &= (uint8_t)~RIGHT_LINE_PINS;
        Serial.println("CALIBRATE line | RIGHT sensor dark on the floor: right line sensor OFF for this run, left only");
      }
      if (!reason && it5CalLineN && it5CalDark[0] * 2 > it5CalLineN)
        reason = "CALIBRATE: line sensor reads tape at the start";
      Serial.print("CALIBRATE line | dark fraction left "); Serial.print(it5CalLineN ? 100.0f * it5CalDark[0] / it5CalLineN : 0, 0);
      Serial.print(" % right "); Serial.print(it5CalLineN ? 100.0f * it5CalDark[1] / it5CalLineN : 0, 0); Serial.println(" %");
      if (reason) { enterFault(reason); return true; }
      // Blend the 1.5 s bias with the boot calibration, weighted by sample count.
      const float n = (float)calCount + it5CalN;
      gyroBias = scaled(minus(scaled(gyroBias, (float)calCount), scaled(it5CalSum, -1.0f)), 1.0f / n);
      it5BiasAtStartZ = gyroBias.z;
      currentHeading = prevYawRateDps = yawRateDps = 0.0f;
      haveYawRate = false;
      it5HeadingBase = it5LaneHeading = 0.0f;
      if (!it3ArmMotion()) {
        Serial.println("IT5: arm blocked at end of CALIBRATE:");
        it3PrintSafety();
        enterFault("CALIBRATE: safety inputs not ready (battery, IR or ToF)");
        return true;
      }
      it5EnterSweep("calibration done (T2)", (float)it5CalN);
      return true;
    }

    case ST_LANE: {
      if (it5LaneTickMs) { const uint32_t d = now - it5LaneTickMs; it5LaneDriveMs += d < 50 ? d : 50; }
      it5LaneTickMs = now;
      const uint8_t dir = fabsf(wrapAngle(it5LaneHeading - it5HeadingBase)) > 90.0f ? 1 : 0;
      if (it5TapePending) {
        if (!it5LaneInterrupted && it5LaneDriveMs > 3000) it5LearnedLaneMs[dir] = it5LaneDriveMs;
        it5StartPushOut(false, it5LaneHeading, "line follower sees tape (T3)");
        return true;
      }
      const float vEst = it5DriveCmsEst();
      const bool endZone = it5LearnedLaneMs[dir] ? it5LaneDriveMs >= it5LearnedLaneMs[dir] * 3 / 4
                                                 : it5LaneDriveMs * vEst * 0.001f >= IT5_ARENA_LANE_CM - IT5_END_ZONE_CM;
      // Rule 3: outside-side ToF on an edge lane needs confirmation from the ultrasonic or the other ToF.
      uint16_t tofL = it3TofMm[0], tofR = it3TofMm[1];
      if (it5EdgeLane) {
        const bool outerLeft = wrapAngle(it5HeadingBase - 90.0f * it5ShiftDir - it5LaneHeading) > 0.0f;
        const bool usNear = it4UsStatus == IT4_US_OK && it4UsCm >= 2.0f && it4UsCm < IT4_NEAR_CM;
        uint16_t& outer = outerLeft ? tofL : tofR;
        const uint16_t inner = outerLeft ? tofR : tofL;
        if (outer && !inner && !usNear && outer <= IT4_AVOID_CM * 10) {
          if (it5SceneryIgnored++ % 20 == 0) {
            Serial.print("IT5 scenery | edge lane: "); Serial.print(outerLeft ? "left" : "right");
            Serial.print(" ToF "); Serial.print(outer); Serial.println(" mm alone, ignored (outside the tape)");
          }
          outer = 0;
        }
      }
      const char* src = "";
      float fused = it4FrontCm(tofL, tofR, &src);
      // 2026-12-10 (runs 23, 25, 27b): AVOID triggered on ultrasonic-only returns (both ToF none) from the floor/low
      // cube piles. Arena boxes are tall enough for the 6 cm ToFs, so in a lane a front target needs a ToF within
      // 15 cm of it (ultrasonic-only returns are logged and ignored). IR/ToF E_STOP paths are unchanged.
      if (fused > 0 && fused <= IT4_AVOID_CM) {
        const float lim = fused * 10.0f + 150.0f;
        const bool tofSees = (tofL && tofL <= lim) || (tofR && tofR <= lim);
        if (!tofSees) {
          if (now - it5FrontArtifactLogMs >= 1000) {
            it5FrontArtifactLogMs = now; ++it5FrontArtifacts;
            Serial.print("IT5 scenery | front "); Serial.print(fused, 1); Serial.print(" cm from "); Serial.print(src);
            Serial.print(" but no ToF within 15 cm (L/R mm "); Serial.print(tofL); Serial.print('/'); Serial.print(tofR);
            Serial.println("): ultrasonic-only return, ignored");
          }
          fused = 0;
        }
      }
      // Closing check (floor marks): track the target from its first reading inside 45 cm.
      if (fused > 0 && fused <= 45.0f) {
        if (!it5FrontSinceMs) { it5FrontSinceMs = now ? now : 1; it5FrontFirstCm = fused; }
      } else {
        it5FrontSinceMs = 0;
      }
      if (fused > 0 && fused > IT5_END_TURN_CM - 4.0f && fused <= IT4_AVOID_CM) {   // under 8 cm: E_STOP covers it anyway
        const uint32_t held = it5FrontSinceMs ? now - it5FrontSinceMs : 0;
        const float closed = it5FrontFirstCm - fused, need = 0.4f * vEst * held * 0.001f;
        if (held < 250 || closed < need) {
          if (held >= 1500 && now - it5FrontArtifactLogMs >= 2000) {
            it5FrontArtifactLogMs = now; ++it5FrontArtifacts;
            Serial.print("IT5 scenery | front "); Serial.print(fused, 1); Serial.print(" cm from "); Serial.print(src);
            Serial.print(" is not getting closer (closed "); Serial.print(closed, 1); Serial.print(" cm in ");
            Serial.print(held); Serial.println(" ms): floor mark/reflection, ignored");
          }
          fused = 0;   // not (yet) a real obstacle: keep driving
        }
      }
      if (fused > 0 && fused <= IT4_AVOID_CM) {
        if (!endZone) {
          stopMotors();
          // 2026-12-10 run 29: AVOID always detours LEFT (the right Sharp must track the box). When the open, unswept
          // side is on the robot's RIGHT, a left detour heads back toward the edge it started from (it hit the right
          // side tape). Then the box is treated as the lane end: U-turn here toward the open side, no detour.
          // Run 31: a box seen by the left ToF alone needs the ToF to agree with the fused range.
          const bool leftAgrees = !it3TofMm[0] || it3TofMm[0] <= (uint16_t)(fused * 10.0f + 150.0f);
          if (leftAgrees && it5BoxUTurnInstead(fused, src)) return true;
          it5EnterAvoid("front obstacle within 30 cm (T6)");
          return true;
        }
        // Rule 2: end of the lane, target is most likely the wall past the tape.
        if (!it5EndZoneLogged) {
          it5EndZoneLogged = true;
          Serial.print("IT5 scenery | end zone (lane drive "); Serial.print(it5LaneDriveMs); Serial.print(" ms): front ");
          Serial.print(fused, 1); Serial.print(" cm from "); Serial.print(src); Serial.println(", no AVOID, slowing to the tape");
        }
        if (fused <= IT5_END_TURN_CM) {
          Serial.print("IT5 scenery | end zone target "); Serial.print(fused, 1);
          Serial.println(" cm before any tape: turning round here (no push-out)");
          stopMotors();
          if (!it5LaneInterrupted) it5LearnedLaneMs[dir] = it5LaneDriveMs;
          it5StartUTurn("end-zone obstacle within 12 cm, U-turn without push-out");
          return true;
        }
      }
      if (it4NewUs) {
        it4NewUs = false;
        float closing;
        // Rule 1: ego-motion. Static scenery closes at about the robot's own speed; only faster means it moves at us.
        // Run 16: ultrasonic-only YIELD (51.8 -> 43.4 cm, both ToF no target), likely the table edge in the wide
        // ultrasonic cone. A target must also be seen by a ToF (within 20 cm of the ultrasonic range or nearer).
        const bool tofSees = (tofL && tofL * 0.1f <= it4UsCm + 20.0f) || (tofR && tofR * 0.1f <= it4UsCm + 20.0f);
        const bool fast = it4WinN && tofSees && it4ClosingSpeed(closing) && closing - vEst > IT4_CLOSING_CMS;
        it5YieldHits = fast ? it5YieldHits + 1 : 0;
        if (fast && !endZone && it5YieldHits >= 2) { it5EnterYield(closing); return true; }
      }
      if (endZone && fused > 0 && fused <= IT4_AVOID_CM) {   // slow approach to the tape
        const int saved = BASE_PWM;
        BASE_PWM = max(70, BASE_PWM * 3 / 4);
        driveStraightHold(it5LaneHeading);
        BASE_PWM = saved;
        return true;
      }
      if (el >= IT5_LANE_TIMEOUT_MS) { enterFault("SWEEP: no tape within 90 s on this lane"); return true; }
      driveStraightHold(it5LaneHeading);
      return true;
    }

    // ---- PUSH_OUT (IT2 timing: push f ms at PUSH_PWM, reverse r ms at power v with heading hold) ----
    case ST_P_BRAKE:
      stopMotors();
      if (el < TRAVEL_SETTLE_MS) return true;
      it5SetStep(ST_P_PUSH);
      setMotors(PUSH_PWM, PUSH_PWM);
      return true;
    case ST_P_PUSH:
      if (el < pushMs) { setMotors(PUSH_PWM, PUSH_PWM); return true; }
      stopMotors();
      it5SetStep(ST_P_SETTLE);
      return true;
    case ST_P_SETTLE:
      if (el < PUSH_PAUSE_MS) return true;
      it5SetStep(ST_P_RETREAT);
      driveReverseHold(it5PushHeading);
      return true;
    case ST_P_RETREAT:
      if (el < retreatMs) { driveReverseHold(it5PushHeading); return true; }
      stopMotors();
      it5SetStep(ST_P_RSETTLE);
      return true;
    case ST_P_RSETTLE:
      if (el < TRAVEL_SETTLE_MS) return true;
      if (tapeMask) Serial.println("IT5 note: line sensor still on tape after the reverse (raise r).");
      if (it5PushTurnaround) it5StartTurnaround("push-out done, turn round (T4)");
      else it5StartUTurn("push-out done (T4)");
      return true;

    // ---- U_TURN ----
    case ST_U_TURN1:
      if (!runHeadingTurn(targetHeading)) return true;
      it5Turn1Err = currentHeading - targetHeading;
      it5SetStep(ST_U_PAUSE1);
      return true;
    case ST_U_PAUSE1:
      if (el < TURN_PAUSE_MS) return true;
      it5ShiftDriveMs = (uint32_t)it5ShiftMsNow();
      it5TapePending = false;
      it5SetStep(ST_U_SHIFT);
      startTravelEstimate();   // IMU estimate of the shift leg (IT1 method), printed after the second turn
      return true;
    case ST_U_SHIFT:
      if (it5TapePending) {
        // Side boundary: back off, then sweep back the other way on the following U-turns.
        it5TapePending = false;
        ++it5SideTapes;
        Serial.print("IT5: side tape during lane shift after "); Serial.print(el);
        Serial.println(" ms. Reversing, then flipping the shift direction.");
        it5SetStep(ST_U_SIDE_BACK);
        return true;
      }
      if (el < it5ShiftDriveMs) { driveStraightHold(targetHeading); return true; }
      // Runs 34/34b: battery sag under load halved the timed shift (IMU 7.7 / 8.4 cm at peak 8.6 / 10 cm/s).
      // Keep driving while the IMU travel estimate is under 17 cm, up to 1.6x the timed shift. Never shorter.
      if (el < it5ShiftDriveMs * 8 / 5 && collectingTravel && magnitude(travelPosition) < 17.0f) {
        if (!it5ShiftExtended) {
          it5ShiftExtended = true;
          Serial.print("IT5 lane shift short (IMU "); Serial.print(magnitude(travelPosition), 1);
          Serial.println(" cm at the timed end): extending, max 1.6x");
        }
        driveStraightHold(targetHeading); return true;
      }
      it5ShiftExtended = false;
      stopMotors();
      it5SetStep(ST_U_PAUSE2);
      return true;
    case ST_U_SIDE_BACK:
      if (el < retreatMs / 2) { driveReverseHold(targetHeading); return true; }
      stopMotors();
      it5ShiftDir = -it5ShiftDir;
      it5EdgeLaneNext = true;
      it5SetStep(ST_U_PAUSE2);
      return true;
    case ST_U_PAUSE2:
      if (el < TRAVEL_SETTLE_MS) return true;
      if (collectingTravel) shiftEstimate = finishTravelEstimate();
      targetHeading = it5NextLane;
      it5SetStep(ST_U_TURN2);
      startPivot(now);
      return true;
    case ST_U_TURN2: {
      if (!runHeadingTurn(targetHeading)) return true;
      const float finalErr = currentHeading - targetHeading;
      it5LaneHeading = it5NextLane;
      ++it5Lanes;
      it5LaneDriveMs = 0; it5LaneInterrupted = false; it5EndZoneLogged = false;
      // Run 28: after a turnaround (tape met in AVOID) the next lane can start anywhere along the arena; the far tape
      // came ~4 s in and the early-tape gate would have ignored it. No gate and no lane-length learning for that lane.
      it5LaneNoGate = it5TurnaroundPending; it5TurnaroundPending = false;
      if (it5LaneNoGate) { it5LaneInterrupted = true; Serial.println("IT5 lane after turnaround | early-tape gate off for this lane"); }
      it5EdgeLane = it5EdgeLaneNext; it5EdgeLaneNext = false;
      Serial.print("U-turn | first error "); Serial.print(it5Turn1Err, 2);
      Serial.print(" deg | final error "); Serial.print(finalErr, 2);
      Serial.print(" deg | shift drive "); Serial.print(it5ShiftDriveMs); Serial.print(" ms");
      printTravelEstimate(shiftEstimate);
      Serial.print(" | gyro Z bias change "); Serial.print((gyroBias.z - it5BiasAtStartZ) * 1000.0f, 1);
      Serial.print(" mdps since start ("); Serial.print(it5ZuptN); Serial.print(" still samples)");
      Serial.println();
      shiftEstimate = {};
      if (it5Single) {
        stopMotors();
        it3Enabled = false;
        it5LogEvent(it5State, IT5_IDLE, "U test complete, disarmed", finalErr);
        it5State = IT5_IDLE;
        activeMode = MODE_IDLE;
        activePhase = PHASE_NONE;
        it5Step = ST_NONE;
        Serial.println("IT5 U test done. Measure lane spacing (R5 20 +- 2 cm), then set Z <ms> if needed.");
        return true;
      }
      it5EnterSweep("two turns and lane shift done (T5)", finalErr);
      return true;
    }

    // ---- AVOID ----
    case ST_A_REALIGN:
    case ST_A_REALIGN_END:
      if (!runHeadingTurn(targetHeading)) return true;
      if (it5Step == ST_A_REALIGN_END) { it5EnterSweep("heading back within 5 deg after realign (T7)", currentHeading - it5LaneHeading); return true; }
      it5SetStep(ST_A_APPROACH);
      return true;

    case ST_A_APPROACH: {
      if (it5TapePending) return true;   // handled above
      const char* src = "";
      const float fused = it4FrontCm(it3TofMm[0], it3TofMm[1], &src);
      if (fused > 0 && fused <= IT4_AVOID_CM) {
        stopMotors();
        float speed;
        const bool measured = it4ClosingSpeed(speed) && speed >= 3.0f && speed <= 30.0f;
        if (measured) { it5SpeedCms = speed; it5SpeedMeasured = true; }
        it4SpeedMeasured = measured;
        it4SpeedCms = measured ? speed : it5SpeedCms;
        it4TriggerCm = fused;
        it4TriggerTofL = it3TofMm[0];
        it4TriggerTofR = it3TofMm[1];
        it4UsAtTrigger = it4UsStatus == IT4_US_OK ? it4UsCm : 0;
        it4FusedAtTrigger = it4FrontCm(it3TofMm[0], it3TofMm[1], &it4TriggerSrc);
        it4AvoidDir = 1;      // IT4 rule: always avoid left so the box passes the right Sharp (single IR is on the left)
        it4SharpSide = 1;
        it5SetStep(ST_A_IT4);
        activePhase = PHASE_S_BRAKE;
        phaseStartMs = now;
        return false;
      }
      if (fused <= 0 || fused > IT4_NEAR_CM) {
        if (!it5LostSinceMs) it5LostSinceMs = now;
        if (now - it5LostSinceMs >= IT5_AVOID_LOST_MS) { it5EnterSweep("obstacle gone before 30 cm"); return true; }
      } else {
        it5LostSinceMs = 0;
      }
      if (el >= IT5_AVOID_APPROACH_MS) { it5EnterSweep("AVOID approach timeout, resuming lane"); return true; }
      driveStraightHold(it5LaneHeading);
      return true;
    }

    case ST_A_IT4: {
      if (activePhase != PHASE_S_FINISH) return false;   // IT4 S_BRAKE .. S_TAIL run unchanged
      if (now - phaseStartMs < TRAVEL_SETTLE_MS) return true;
      const float headErr = wrapAngle(currentHeading - it5LaneHeading);
      Serial.print("IT5 AVOID pass | trigger "); Serial.print(it4TriggerCm, 1);
      Serial.print(" cm | sidestep "); Serial.print(it4OffsetCm, 1);
      Serial.print(" cm | Sharp "); Serial.print(it4SharpEngaged ? "found box" : "never found box");
      if (it4WinPresent) { Serial.print(' '); Serial.print(it4SharpMin, 1); Serial.print('-'); Serial.print(it4SharpMax, 1); Serial.print(" cm"); }
      Serial.print(it4SharpPassed ? " | T7 clear" : " | T7 clear not confirmed");
      Serial.print(" | heading error "); Serial.print(headErr, 2); Serial.println(" deg");
      if (it4NearContact) {
        it4NearContact = false;
        stopMotors();
        it3Enabled = false;
        ++it5EStops;
        it5SetStep(ST_ESTOP);
        it5ClearSinceMs = 0;
        it5SetState(IT5_E_STOP, "near-contact guard: front-right ToF <= 150 mm while passing");
        return true;
      }
      if (fabsf(headErr) <= IT4_HEADING_TOL_DEG) {
        it5EnterSweep(it4SharpPassed ? "Sharp clear, heading within 5 deg (T7)" : "pass ended, Sharp clear NOT confirmed", headErr);
      } else {
        targetHeading = it5LaneHeading;
        it5SetStep(ST_A_REALIGN_END);
        startPivot(now);
      }
      return true;
    }

    // ---- YIELD (IT4 moving logic) ----
    case ST_YIELD: {
      stopMotors();
      if (el >= IT5_YIELD_MAX_MS) {
        if (it5BoxUTurnInstead(it4UsCm, "ultrasonic (after YIELD)")) return true;
        it5EnterAvoid("still yielding after 15 s, treated as static"); return true;
      }
      if (!it4NewUs) return true;
      it4NewUs = false;
      const uint16_t tofMin = it4TofMinMm();
      const bool usNear = it4UsStatus == IT4_US_OK && it4UsCm >= 2.0f && it4UsCm < IT4_NEAR_CM;
      const bool near = usNear || (tofMin && tofMin < IT4_NEAR_CM * 10.0f);
      if (near) {
        it5ClearSinceMs = 0;
        float closing;
        if (usNear && it4ClosingSpeed(closing) && fabsf(closing) <= IT4_CLOSING_CMS) {
          if (!it5StaticSinceMs) it5StaticSinceMs = now;
          if (now - it5StaticSinceMs >= IT4_STATIC_MS) {
            if (it5BoxUTurnInstead(it4UsCm, "ultrasonic (after YIELD)")) return true;
            it5EnterAvoid("within 60 cm, |closing| <= 5 cm/s for 3 s (T10)"); return true;
          }
        } else {
          it5StaticSinceMs = 0;
        }
      } else {
        it5StaticSinceMs = 0;
        if (!it5ClearSinceMs) it5ClearSinceMs = now;
        if (now - it5ClearSinceMs >= IT5_CLEAR_MS) { it5EnterSweep("path clear for 1 s (T9)", (float)(now - it5ClearSinceMs)); return true; }
      }
      return true;
    }

    // ---- E_STOP: motors off until clear and safe for 1 s (T13) ----
    case ST_ESTOP: {
      stopMotors();
      if (it5TofReinitPending) {
        if ((int32_t)(now - it5TofReinitAtMs) < 0) return true;
        const bool ok = it3InitTof(false);
        lastGoodImuUs = lastImuPollUs = micros();   // robot is stopped; skip the IMU gap from the re-init
        watchdogReset();
        ++it5TofReinitTries;
        Serial.print("IT5 ToF re-init "); Serial.print(ok ? "OK" : "failed"); Serial.print(" | try ");
        Serial.print(it5TofReinitTries); Serial.print(" | recovery "); Serial.print(it5TofRecoveries);
        Serial.print(" of "); Serial.println(IT5_TOF_RECOVERY_MAX);
        if (ok) { it5TofReinitPending = false; it5ClearSinceMs = 0; return true; }
        if (it5TofReinitTries >= IT5_TOF_REINIT_TRIES) { it5TofReinitPending = false; enterFault("ToF re-init failed 3 times"); return true; }
        it5TofReinitAtMs = millis() + 500;
        return true;
      }
      bool clear = digitalRead(IT3_IR[0]) == HIGH && digitalRead(IT3_IR[1]) == HIGH && it3TofInitialized &&
                   !it3BatteryLock && it3BatteryCount == 8 && it3PackV >= it3LowBattV + 0.1f;
      for (uint8_t i = 0; i < 2 && clear; ++i) {
        clear = now - it3TofFreshAt[i] <= IT5_TOF_FRESH_MS && (!it3TofMm[i] || it3TofMm[i] > IT5_ESTOP_CLEAR_MM);
      }
      if (!clear) { it5ClearSinceMs = 0; return true; }
      if (!it5ClearSinceMs) it5ClearSinceMs = now;
      if (now - it5ClearSinceMs < IT5_CLEAR_MS) return true;
      if (!it3ArmMotion()) { it5ClearSinceMs = now; return true; }
      if (it5TofStopUStep) {
        const uint8_t u = it5TofStopUStep;
        it5TofStopUStep = 0;
        targetHeading = u == 1 ? it5ShiftTarget : it5NextLane;
        it5SetStep(u == 1 ? ST_U_TURN1 : ST_U_TURN2);
        startPivot(millis());
        it5SetState(IT5_U_TURN, u == 1 ? "ToF recovered, U-turn resumed (turn 1 + shift)" : "ToF recovered, U-turn resumed (turn 2)");
        return true;
      }
      if (it5TofStopInLane) {
        it5TofStopInLane = false;
        it5EnterSweep("ToF recovered, same lane resumed (no obstacle)");
        return true;
      }
      it5EnterAvoid("clear and safe for 1 s (T13)");
      return true;
    }

    default:
      return true;
  }
}

// Operator stop (s) during a run: motors off, logged, not a DONE.
void it5Abort() {
  it5EndRun(IT5_IDLE, "operator stop (s)");
}
