// SYSC 4805 Team Cerulean - UT12: watchdog, fault handling and battery monitor (owner M4), revised
// Board: Arduino Due (Programming Port). Serial Monitor 115200, line ending "Newline".
// Requirements: R15, R16, R17. Pass (Table 9): watchdog reset within 300 ms of the last refresh,
// restarting in FAULT with the motor-enable output off, on 10 of 10; FAULT within 100 ms of an
// injected fault; battery FAULT within 100 ms after the average has been below 6.6 V for 2 s;
// restart only with average >= 6.7 V and the start button, outside a timed run.
//
// Wiring:
//   Battery divider 2.2k (top) / 1.2k (bottom) -> A0. For the test, feed the divider from a bench
//   supply stepped from 7.4 V down to 6.4 V (Due GND to supply GND).
//   D22 start button to GND (internal pull-up)
//   D26 motor-enable output (HIGH = motors allowed). Motor PWM pins D6/D7 are held LOW in FAULT.
//   AD2: CH1 D48 (toggles on every watchdog refresh), CH2 D50 (HIGH while the sketch runs; drops
//   at reset). Watchdog timing = last D48 edge -> D50 falling edge (must be <= 300 ms).
//   D52 goes HIGH at the moment a fault is injected (for timing injection -> D26 LOW on the AD2).
//
// Commands:
//   h        hang: forced infinite loop. The watchdog must reset the Due, which restarts in FAULT
//   f <n>    inject a fault status from handler n (1 motors, 2 IMU, 3 line, 4 ToF, 5 ultrasonic,
//            6 IR/Sharp, 7 LED link) through the stub, and time FAULT + motor-enable off
//   r        start a timed run (stub: 290 s) so restart blocking can be checked
//   b        print the battery average
//   ?        help
// Battery: lower the bench supply below 6.6 V and hold it. FAULT must come within 100 ms after the
// 2 s. Then raise it: restart (start button) must be blocked below 6.7 V and allowed at or above it.

// Watchdog: the Due core calls watchdogSetup() during start-up; enabling it here sets the 250 ms
// timeout (the WDT mode register can be written only once after reset).
void watchdogSetup(void) { watchdogEnable(250); }

const uint8_t PIN_BATT = A0, PIN_START = 22, PIN_MOTOR_EN = 26, PWM_L = 6, PWM_R = 7;
const uint8_t PIN_WDT_TOGGLE = 48, PIN_ALIVE = 50, PIN_INJECT = 52;
const float DIVIDER = 1.2f / (2.2f + 1.2f);
const float V_FAULT = 6.6f, V_RESTART = 6.7f;
const uint32_t BATT_PERIOD_MS = 125;      // 8 Hz
const uint32_t LOW_HOLD_MS = 2000;
const uint32_t RUN_MS = 290000UL;

enum SysState : uint8_t { ST_IDLE, ST_RUN, ST_FAULT };
enum Status : uint8_t { OK = 0, ERR_SENSOR = 1, ERR_BATTERY = 2, ERR_WATCHDOG = 3 };
const char* const HANDLERS[8] = {"", "motors", "IMU", "line follower", "ToF", "ultrasonic", "IR/Sharp", "LED link"};

SysState sys = ST_IDLE;
uint8_t faultCause = OK;
bool runActive = false;
uint32_t runStartMs = 0;
uint8_t injected = 0;       // stub: the handler number that returns an error
uint32_t injectUs = 0;

// ---------------- stub handlers (each returns a status code, R16) ----------------
uint8_t stubHandler(uint8_t n) { return injected == n ? ERR_SENSOR : OK; }

// ---------------- battery monitor ----------------
float battSamples[8]; uint8_t battIdx = 0, battN = 0;
float battAvg = 0;
uint32_t battLastMs = 0, lowSinceMs = 0;
bool lowActive = false;

void batteryUpdate() {
  if (millis() - battLastMs < BATT_PERIOD_MS) return;
  battLastMs = millis();
  uint32_t s = 0; for (int k = 0; k < 4; k++) s += analogRead(PIN_BATT);
  float v = (s / 4.0f) * 3.3f / 4095.0f / DIVIDER;
  battSamples[battIdx] = v; battIdx = (battIdx + 1) & 7; if (battN < 8) battN++;
  float sum = 0; for (uint8_t i = 0; i < battN; i++) sum += battSamples[i];
  battAvg = sum / battN;
  if (battN == 8 && battAvg < V_FAULT) { if (!lowActive) { lowActive = true; lowSinceMs = millis(); } }
  else lowActive = false;
}

// ---------------- fault manager ----------------
void motorsOff() { digitalWrite(PIN_MOTOR_EN, LOW); analogWrite(PWM_L, 0); analogWrite(PWM_R, 0); }
void enterFault(uint8_t cause) {
  motorsOff();                       // first, so the motor-enable timing is as short as possible
  sys = ST_FAULT; faultCause = cause;
}
const char* causeName(uint8_t c) { return c == ERR_SENSOR ? "sensor fault" : c == ERR_BATTERY ? "low battery" : c == ERR_WATCHDOG ? "watchdog reset" : "none"; }

bool resetWasWatchdog() {
  return ((RSTC->RSTC_SR & RSTC_SR_RSTTYP_Msk) >> RSTC_SR_RSTTYP_Pos) == 2;   // 2 = watchdog reset
}

// ---------------- start button (50 ms debounce, non-blocking) ----------------
bool startPressed() {
  static int stable = HIGH, lastRaw = HIGH; static uint32_t lastChange = 0;
  int raw = digitalRead(PIN_START);
  if (raw != lastRaw) { lastRaw = raw; lastChange = millis(); }
  if (raw != stable && millis() - lastChange >= 50) { stable = raw; if (stable == LOW) return true; }
  return false;
}

void help() { Serial.println(F("h hang (watchdog) | f <1-7> inject fault | r timed run | b battery | ? help")); }

void handleLine(String cmd) {
  cmd.trim(); if (!cmd.length()) return;
  String arg = cmd.substring(1); arg.trim();
  switch (cmd[0]) {
    case 'h':
      Serial.println(F("forcing an infinite loop: the watchdog should reset the Due"));
      Serial.flush();
      while (true) {}                                 // no refresh from here on
    case 'f': {
      int n = arg.toInt();
      if (n < 1 || n > 7) { Serial.println(F("usage: f <1-7>")); break; }
      if (sys == ST_FAULT) { Serial.println(F("already in FAULT: clear it first (start button)")); break; }
      digitalWrite(PIN_INJECT, HIGH); injectUs = micros(); injected = n;   // the stub now returns an error
      break;
    }
    case 'r':
      if (sys == ST_FAULT) { Serial.println(F("in FAULT: cannot start")); break; }
      runActive = true; runStartMs = millis(); sys = ST_RUN; digitalWrite(PIN_MOTOR_EN, HIGH);
      Serial.println(F("timed run started (motor-enable HIGH)"));
      break;
    case 'b': Serial.print(F("battery average ")); Serial.print(battAvg, 3); Serial.println(F(" V")); break;
    case '?': help(); break;
    default: Serial.println(F("unknown command, ? for help"));
  }
}

String line;
bool toggle = false;
void refreshWatchdog() { watchdogReset(); toggle = !toggle; digitalWrite(PIN_WDT_TOGGLE, toggle); }

void setup() {
  pinMode(PIN_MOTOR_EN, OUTPUT); motorsOff();
  pinMode(PIN_WDT_TOGGLE, OUTPUT); pinMode(PIN_INJECT, OUTPUT); digitalWrite(PIN_INJECT, LOW);
  pinMode(PIN_ALIVE, OUTPUT); digitalWrite(PIN_ALIVE, HIGH);
  pinMode(PIN_START, INPUT_PULLUP);
  analogReadResolution(12);
  Serial.begin(115200);
  uint32_t t0 = millis(); while (!Serial && millis() - t0 < 2000) refreshWatchdog();   // keep refreshing
  Serial.println(F("\nUT12 watchdog / fault / battery test (M4)"));
  if (resetWasWatchdog()) {
    enterFault(ERR_WATCHDOG);
    Serial.print(F("restarted after a WATCHDOG reset -> FAULT, motor-enable "));
    Serial.println(digitalRead(PIN_MOTOR_EN) ? F("HIGH  FAIL") : F("LOW  PASS"));
  } else Serial.println(F("normal start, state IDLE"));
  help();
}

void loop() {
  refreshWatchdog();                                  // once per pass of the main loop
  batteryUpdate();

  // Fault manager: poll every handler's status code each loop.
  if (sys != ST_FAULT) {
    for (uint8_t n = 1; n <= 7; n++) {
      if (stubHandler(n) != OK) {
        enterFault(ERR_SENSOR);
        float ms = (micros() - injectUs) / 1000.0f;
        digitalWrite(PIN_INJECT, LOW);
        Serial.print(F("fault from ")); Serial.print(HANDLERS[n]); Serial.print(F(" handler -> FAULT, motor-enable LOW after "));
        Serial.print(ms, 3); Serial.println(ms <= 100 ? F(" ms  PASS (<= 100 ms)") : F(" ms  FAIL"));
        break;
      }
    }
    if (sys != ST_FAULT && lowActive && millis() - lowSinceMs >= LOW_HOLD_MS) {
      uint32_t late = millis() - lowSinceMs - LOW_HOLD_MS;
      enterFault(ERR_BATTERY);
      Serial.print(F("battery average below 6.6 V for 2 s -> FAULT ")); Serial.print(late);
      Serial.print(F(" ms after the 2 s (avg ")); Serial.print(battAvg, 2); Serial.println(late <= 100 ? F(" V)  PASS") : F(" V)  FAIL"));
    }
  }

  if (runActive && millis() - runStartMs >= RUN_MS) { runActive = false; if (sys == ST_RUN) { sys = ST_IDLE; motorsOff(); } Serial.println(F("timed run ended")); }

  if (startPressed()) {
    if (sys != ST_FAULT) Serial.println(F("start pressed (not in FAULT)"));
    else if (runActive) Serial.println(F("restart BLOCKED: still inside a timed run"));
    else if (battAvg < V_RESTART) { Serial.print(F("restart BLOCKED: battery average ")); Serial.print(battAvg, 2); Serial.println(F(" V < 6.7 V")); }
    else {
      injected = 0; sys = ST_IDLE; faultCause = OK;
      Serial.print(F("FAULT cleared -> IDLE (battery average ")); Serial.print(battAvg, 2); Serial.println(F(" V >= 6.7 V)"));
    }
  }

  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { handleLine(line); line = ""; } else line += ch;
  }
}
