// UT10 Due on-board timing variant. Send v for one motor-enable pin timing run.
// SYSC 4805 Team Cerulean - UT10 test rig, Arduino Due side
// State machine (10 states, T1-T16), run timer, start input, state code link to the Nano Every.
// Sensors and motors are NOT connected: events are injected from the Serial Monitor.
//
// Wiring:
//   D18 (TX1) -> shifter LV2, shifter HV2 -> Nano RX    (one-byte state code, 115200 baud)
//   D22       -> start button or jumper to GND          (LOW = pressed)
//   D24       -> AD2 CH1: toggles on every state change
//   D26       -> AD2 CH2: HIGH when motors would be commanded on (no motors attached)
//
// Serial Monitor (Programming Port, 115200). Send one character:
//   b start button     c calibration done   l tape detected    p push-out done
//   u U-turn done      o static obstacle    k avoid clear      m closing object
//   r clear for 1 s    s static for 3 s     e emergency        f sensor fault
//   x fault cleared    t 290 s timer reached
//   a logic self-test  w walk all 16 transitions (1.5 s per step, from IDLE)   ? help
//
// A press on D22 starts a timed run: CALIBRATE finishes by itself after 2 s (stub).
// Serial 'b' starts a manual run: CALIBRATE waits for 'c'.
// The 290 s timer runs in both. Press the Due RESET button between runs.

enum State : uint8_t { IDLE, CALIBRATE, SWEEP, PUSH_OUT, U_TURN, AVOID, YIELD_ST, E_STOP, FAULT_ST, DONE, NUM_STATES };
enum Event : uint8_t { EV_BTN, EV_CAL, EV_TAPE, EV_PUSH, EV_TURN, EV_OBST, EV_AVOID_CLR, EV_CLOSING,
                       EV_CLEAR_1S, EV_STATIC_3S, EV_ESTOP, EV_FAULT, EV_FAULT_CLR, EV_TIMER, EV_NONE };

const char* const STATE_NAMES[NUM_STATES] = { "IDLE", "CALIBRATE", "SWEEP", "PUSH_OUT", "U_TURN",
                                              "AVOID", "YIELD", "E_STOP", "FAULT", "DONE" };

const int PIN_BTN = 22, PIN_MARK = 24, PIN_MOTOR = 26;
const unsigned long DEBOUNCE_MS = 50, CAL_MS = 2000, RUN_MS = 290000UL, RESEND_MS = 250, WALK_MS = 1500;

State state = IDLE;
bool runActive = false, faultActive = false, autoCal = false, markLevel = false;
unsigned long runStart = 0, calStart = 0, lastSend = 0;

const unsigned long MOTOR_LIMIT_US = 3000000UL;
unsigned long motorStartUs = 0;
bool waitingForMotorEnable = false;

bool motorPinIsHigh() {
  // The Due core caches digitalRead() for pins configured as outputs.
  // PIO_PDSR reports the actual level at the pin instead.
  const PinDescription& pin = g_APinDescription[PIN_MOTOR];
  return (pin.pPort->PIO_PDSR & pin.ulPin) != 0;
}

void checkMotorEnable() {
  if (!waitingForMotorEnable) return;

  const bool high = motorPinIsHigh();
  const unsigned long elapsed = micros() - motorStartUs;
  if (!high && elapsed < MOTOR_LIMIT_US) return;

  waitingForMotorEnable = false;
  if (high) {
    Serial.print("D26 HIGH readback after ");
    Serial.print(elapsed);
    Serial.println(elapsed <= MOTOR_LIMIT_US ? " us | PASS" : " us | FAIL (limit 3 s)");
  } else {
    Serial.println("D26 remained LOW for 3 s | FAIL");
  }
}

// Pure transition logic: same inputs always give the same result, so the self-test can call it directly.
// Returns the next state and sets tid to the transition number, or 0 if the event is ignored.
State computeNext(State s, Event e, bool run, bool fault, int& tid) {
  tid = 0;
  bool emergencyStates = (s == SWEEP || s == PUSH_OUT || s == U_TURN || s == AVOID || s == YIELD_ST);

  if (e == EV_FAULT) { if (s != FAULT_ST) { tid = 14; return FAULT_ST; } return s; }
  if (e == EV_TIMER) { if (emergencyStates || s == CALIBRATE || s == E_STOP) { tid = 16; return DONE; } return s; }
  if (e == EV_ESTOP) { if (emergencyStates) { tid = 12; return E_STOP; } return s; }

  switch (s) {
    case IDLE:      if (e == EV_BTN)       { tid = 1;  return CALIBRATE; } break;
    case CALIBRATE: if (e == EV_CAL)       { tid = 2;  return SWEEP; }     break;
    case SWEEP:     if (e == EV_TAPE)      { tid = 3;  return PUSH_OUT; }
                    if (e == EV_OBST)      { tid = 6;  return AVOID; }
                    if (e == EV_CLOSING)   { tid = 8;  return YIELD_ST; }  break;
    case PUSH_OUT:  if (e == EV_PUSH)      { tid = 4;  return U_TURN; }    break;
    case U_TURN:    if (e == EV_TURN)      { tid = 5;  return SWEEP; }     break;
    case AVOID:     if (e == EV_AVOID_CLR) { tid = 7;  return SWEEP; }
                    if (e == EV_TAPE)      { tid = 11; return PUSH_OUT; }  break;
    case YIELD_ST:  if (e == EV_CLEAR_1S)  { tid = 9;  return SWEEP; }
                    if (e == EV_STATIC_3S) { tid = 10; return AVOID; }     break;
    case E_STOP:    if (e == EV_CLEAR_1S && !fault && run) { tid = 13; return AVOID; } break;
    case FAULT_ST:  if (e == EV_BTN && !fault && !run)     { tid = 15; return IDLE; }  break;
    default: break;  // DONE only leaves through T14
  }
  return s;
}

bool motorsOn(State s) { return s == SWEEP || s == PUSH_OUT || s == U_TURN || s == AVOID; }

// Returns the transition number taken, or 0 if the event was ignored.
int applyEvent(Event e) {
  const unsigned long eventAtUs = micros();
  unsigned long now = millis();
  if (e == EV_FAULT)     faultActive = true;
  if (e == EV_FAULT_CLR) { faultActive = false; Serial.println("fault cleared"); }

  int tid;
  State from = state;
  State next = computeNext(from, e, runActive, faultActive, tid);

  if (e == EV_TIMER) runActive = false;     // the timed run is over, whichever state we are in
  if (tid == 1) {
    runActive = true;
    runStart = now;
    calStart = now;
    motorStartUs = eventAtUs;
    waitingForMotorEnable = !motorPinIsHigh();
    if (!waitingForMotorEnable) Serial.println("D26 already HIGH at start | FAIL");
  }
  if (tid == 0) { if (e != EV_FAULT_CLR) Serial.println("ignored in this state"); return 0; }

  // Motors change before the marker, then the code is sent, so AD2 latency includes the whole path.
  state = next;
  digitalWrite(PIN_MOTOR, motorsOn(state) ? HIGH : LOW);
  markLevel = !markLevel;
  digitalWrite(PIN_MARK, markLevel ? HIGH : LOW);
  Serial1.write((uint8_t)state);
  lastSend = now;

  Serial.print("run_ms="); Serial.print(runActive || tid == 16 ? now - runStart : 0);
  Serial.print("  T"); Serial.print(tid);
  Serial.print("  "); Serial.print(STATE_NAMES[from]);
  Serial.print(" -> "); Serial.println(STATE_NAMES[state]);
  return tid;
}

Event charToEvent(char c) {
  switch (c) {
    case 'b': return EV_BTN;       case 'c': return EV_CAL;      case 'l': return EV_TAPE;
    case 'p': return EV_PUSH;      case 'u': return EV_TURN;     case 'o': return EV_OBST;
    case 'k': return EV_AVOID_CLR; case 'm': return EV_CLOSING;  case 'r': return EV_CLEAR_1S;
    case 's': return EV_STATIC_3S; case 'e': return EV_ESTOP;    case 'f': return EV_FAULT;
    case 'x': return EV_FAULT_CLR; case 't': return EV_TIMER;    default:  return EV_NONE;
  }
}

// ---------- Logic self-test: every transition, every "any state" source, and events that must be rejected ----------
struct Case { State from; Event e; bool run; bool fault; State expect; int tid; };
const Case CASES[] = {
  {IDLE, EV_BTN, 0, 0, CALIBRATE, 1},     {CALIBRATE, EV_CAL, 1, 0, SWEEP, 2},
  {SWEEP, EV_TAPE, 1, 0, PUSH_OUT, 3},    {PUSH_OUT, EV_PUSH, 1, 0, U_TURN, 4},
  {U_TURN, EV_TURN, 1, 0, SWEEP, 5},      {SWEEP, EV_OBST, 1, 0, AVOID, 6},
  {AVOID, EV_AVOID_CLR, 1, 0, SWEEP, 7},  {SWEEP, EV_CLOSING, 1, 0, YIELD_ST, 8},
  {YIELD_ST, EV_CLEAR_1S, 1, 0, SWEEP, 9},{YIELD_ST, EV_STATIC_3S, 1, 0, AVOID, 10},
  {AVOID, EV_TAPE, 1, 0, PUSH_OUT, 11},
  {SWEEP, EV_ESTOP, 1, 0, E_STOP, 12},    {PUSH_OUT, EV_ESTOP, 1, 0, E_STOP, 12},
  {U_TURN, EV_ESTOP, 1, 0, E_STOP, 12},   {AVOID, EV_ESTOP, 1, 0, E_STOP, 12},
  {YIELD_ST, EV_ESTOP, 1, 0, E_STOP, 12},
  {E_STOP, EV_CLEAR_1S, 1, 0, AVOID, 13},
  {IDLE, EV_FAULT, 0, 1, FAULT_ST, 14},   {CALIBRATE, EV_FAULT, 1, 1, FAULT_ST, 14},
  {SWEEP, EV_FAULT, 1, 1, FAULT_ST, 14},  {PUSH_OUT, EV_FAULT, 1, 1, FAULT_ST, 14},
  {U_TURN, EV_FAULT, 1, 1, FAULT_ST, 14}, {AVOID, EV_FAULT, 1, 1, FAULT_ST, 14},
  {YIELD_ST, EV_FAULT, 1, 1, FAULT_ST, 14},{E_STOP, EV_FAULT, 1, 1, FAULT_ST, 14},
  {DONE, EV_FAULT, 0, 1, FAULT_ST, 14},
  {FAULT_ST, EV_BTN, 0, 0, IDLE, 15},
  {CALIBRATE, EV_TIMER, 1, 0, DONE, 16},  {SWEEP, EV_TIMER, 1, 0, DONE, 16},
  {PUSH_OUT, EV_TIMER, 1, 0, DONE, 16},   {U_TURN, EV_TIMER, 1, 0, DONE, 16},
  {AVOID, EV_TIMER, 1, 0, DONE, 16},      {YIELD_ST, EV_TIMER, 1, 0, DONE, 16},
  {E_STOP, EV_TIMER, 1, 0, DONE, 16},
  // Must be rejected (tid 0, state unchanged)
  {FAULT_ST, EV_BTN, 0, 1, FAULT_ST, 0},  // fault not cleared
  {FAULT_ST, EV_BTN, 1, 0, FAULT_ST, 0},  // still inside a timed run
  {FAULT_ST, EV_TIMER, 1, 1, FAULT_ST, 0},
  {FAULT_ST, EV_FAULT, 1, 1, FAULT_ST, 0},
  {E_STOP, EV_CLEAR_1S, 1, 1, E_STOP, 0}, // T13 needs no fault
  {E_STOP, EV_CLEAR_1S, 0, 0, E_STOP, 0}, // T13 needs the timer below 290 s
  {E_STOP, EV_TAPE, 1, 0, E_STOP, 0},
  {DONE, EV_BTN, 0, 0, DONE, 0},          {DONE, EV_ESTOP, 0, 0, DONE, 0},
  {IDLE, EV_TAPE, 0, 0, IDLE, 0},         {IDLE, EV_ESTOP, 0, 0, IDLE, 0},
  {SWEEP, EV_BTN, 1, 0, SWEEP, 0},        {SWEEP, EV_CLEAR_1S, 1, 0, SWEEP, 0},
  {U_TURN, EV_TAPE, 1, 0, U_TURN, 0},     {YIELD_ST, EV_TAPE, 1, 0, YIELD_ST, 0},
  {PUSH_OUT, EV_OBST, 1, 0, PUSH_OUT, 0},
};
const int NUM_CASES = sizeof(CASES) / sizeof(CASES[0]);

void runSelfTest() {
  int fails = 0;
  for (int i = 0; i < NUM_CASES; i++) {
    const Case& c = CASES[i];
    int tid;
    State got = computeNext(c.from, c.e, c.run, c.fault, tid);
    if (got != c.expect || tid != c.tid) {
      fails++;
      Serial.print("FAIL case "); Serial.print(i);
      Serial.print(": from "); Serial.print(STATE_NAMES[c.from]);
      Serial.print(" got "); Serial.print(STATE_NAMES[got]);
      Serial.print(" T"); Serial.println(tid);
    }
  }
  Serial.print("Self-test: "); Serial.print(NUM_CASES - fails); Serial.print("/");
  Serial.print(NUM_CASES); Serial.println(fails ? " passed - FAIL" : " passed - PASS");
}

// ---------- Walk: real transitions through all 16, sent to the Nano so colours and codes can be checked ----------
const char WALK_EVENTS[] = "bclpuokmrmslpuerktfxb";
const int  WALK_TIDS[]   = {1,2,3,4,5,6,7,8,9,8,10,11,4,5,12,13,7,16,14,0,15};
const int  WALK_LEN      = sizeof(WALK_TIDS) / sizeof(WALK_TIDS[0]);
int walkIndex = -1, walkFails = 0;
unsigned long lastWalk = 0;

void serviceWalk(unsigned long now) {
  if (walkIndex < 0 || now - lastWalk < WALK_MS) return;
  lastWalk = now;
  int tid = applyEvent(charToEvent(WALK_EVENTS[walkIndex]));
  if (tid != WALK_TIDS[walkIndex]) {
    walkFails++;
    Serial.print("WALK FAIL at step "); Serial.print(walkIndex);
    Serial.print(": expected T"); Serial.println(WALK_TIDS[walkIndex]);
  }
  if (++walkIndex >= WALK_LEN) {
    walkIndex = -1;
    Serial.println(walkFails ? "Walk finished - FAIL" : "Walk finished - all transitions correct");
  }
}

void printHelp() {
  Serial.println("b start  c cal done  l tape  p push done  u turn done  o obstacle  k avoid clear");
  Serial.println("m closing  r clear 1s  s static 3s  e emergency  f fault  x fault clear  t timer");
  Serial.println("a self-test  w walk all transitions  v measure D26 (2 s calibration)  ? help");
}

void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r' || c == ' ') continue;
    if (c == '?') { printHelp(); continue; }
    if (c == 'a') { runSelfTest(); continue; }
    if (c == 'v') {
      if (state != IDLE || walkIndex >= 0) {
        Serial.println("D26 timing needs IDLE. Reset the Due first.");
        continue;
      }
      autoCal = true;
      applyEvent(EV_BTN);
      continue;
    }
    if (c == 'w') {
      if (state != IDLE) { Serial.println("Walk must start from IDLE: press RESET first"); continue; }
      autoCal = false; walkIndex = 0; walkFails = 0; lastWalk = millis();
      Serial.println("Walk started");
      continue;
    }
    Event e = charToEvent(c);
    if (e == EV_NONE) { Serial.println("unknown command, send ? for help"); continue; }
    if (e == EV_BTN) autoCal = false;   // serial start = manual run
    applyEvent(e);
  }
}

void serviceButton(unsigned long now) {   // non-blocking 50 ms debounce
  static int stable = HIGH, lastRaw = HIGH;
  static unsigned long lastChange = 0;
  int raw = digitalRead(PIN_BTN);
  if (raw != lastRaw) { lastRaw = raw; lastChange = now; }
  if (raw != stable && now - lastChange >= DEBOUNCE_MS) {
    stable = raw;
    if (stable == LOW) {
      Serial.println("button pressed");
      autoCal = true;                   // physical start = timed run
      applyEvent(EV_BTN);
    }
  }
}

void setup() {
  pinMode(PIN_BTN, INPUT_PULLUP);
  pinMode(PIN_MARK, OUTPUT);
  pinMode(PIN_MOTOR, OUTPUT);
  // The input-status register requires the PIO peripheral clock.
  pmc_enable_periph_clk(g_APinDescription[PIN_MOTOR].ulPeripheralId);
  digitalWrite(PIN_MARK, LOW);
  digitalWrite(PIN_MOTOR, LOW);
  Serial.begin(115200);
  Serial1.begin(115200);
  Serial.println("UT10 Due on-board timing. Send v from IDLE.");
  printHelp();
  Serial1.write((uint8_t)state);
}

void loop() {
  handleSerial();
  serviceButton(millis());
  serviceWalk(millis());

  const unsigned long now = millis();
  if (state == CALIBRATE && autoCal && now - calStart >= CAL_MS) applyEvent(EV_CAL);
  if (runActive && now - runStart >= RUN_MS) applyEvent(EV_TIMER);
  checkMotorEnable();

  // Resend so the Nano recovers if it started late or a byte was lost. It only logs changes.
  const unsigned long resendAt = millis();
  if (resendAt - lastSend >= RESEND_MS) {
    Serial1.write((uint8_t)state);
    lastSend = resendAt;
  }
}

