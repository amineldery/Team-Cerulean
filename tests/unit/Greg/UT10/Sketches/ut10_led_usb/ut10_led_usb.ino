// UT10 LED unit test. Send one state code at a time over the Nano Every's USB port.
// Common-cathode RGB LED: D3 red, D5 green, D6 blue, each through 220 ohms.

const int RED_PIN = 3;
const int GREEN_PIN = 5;
const int BLUE_PIN = 6;
const uint8_t CALIBRATE_CODE = 1;
const uint8_t FAULT_CODE = 8;

struct LedState {
  const char* name;
  const char* expected;
  uint8_t red;
  uint8_t green;
  uint8_t blue;
};

const LedState STATES[] = {
  {"IDLE",      "solid blue",        0,   0,   255},
  {"CALIBRATE", "pulsing blue",      0,   0,   255},
  {"SWEEP",     "solid green",       0,   255, 0},
  {"PUSH_OUT",  "cyan",              0,   255, 255},
  {"U_TURN",    "magenta",           255, 0,   255},
  {"AVOID",     "solid yellow",      255, 160, 0},
  {"YIELD",     "orange",            255, 50,  0},
  {"E_STOP",    "solid red",         255, 0,   0},
  {"FAULT",     "fast-flashing red", 255, 0,   0},
  {"DONE",      "solid white",       255, 255, 255},
};

const int STATE_COUNT = sizeof(STATES) / sizeof(STATES[0]);
int currentState = -1;

void setLed(uint8_t red, uint8_t green, uint8_t blue) {
  analogWrite(RED_PIN, red);
  analogWrite(GREEN_PIN, green);
  analogWrite(BLUE_PIN, blue);
}

void showState(unsigned long now) {
  const LedState& state = STATES[currentState];
  if (currentState == CALIBRATE_CODE) {
    const unsigned long phase = now % 1000;
    const unsigned long ramp = phase < 500 ? phase : 1000 - phase;
    setLed(0, 0, ramp * 255 / 500);
  } else if (currentState == FAULT_CODE) {
    setLed(now % 200 < 100 ? 255 : 0, 0, 0);
  } else {
    setLed(state.red, state.green, state.blue);
  }
}

void setup() {
  pinMode(RED_PIN, OUTPUT);
  pinMode(GREEN_PIN, OUTPUT);
  pinMode(BLUE_PIN, OUTPUT);
  setLed(0, 0, 0);
  Serial.begin(115200);
  Serial.println("UT10 LED test. Send 0 through 9, one code at a time.");
}

void loop() {
  if (Serial.available() > 0) {
    int code = Serial.read();
    const unsigned long readAtUs = micros();
    if (code == '\r' || code == '\n') return;

    // Accept typed digits and raw one-byte codes from a PC.
    if (code >= '0' && code <= '9') code -= '0';
    if (code < 0 || code >= STATE_COUNT) {
      Serial.println("Invalid code. Send 0 through 9.");
      return;
    }

    currentState = code;
    showState(millis());
    const unsigned long pwmWriteUs = micros() - readAtUs;
    Serial.print("Code ");
    Serial.print(code);
    Serial.print("  ");
    Serial.print(STATES[code].name);
    Serial.print("  |  expected ");
    Serial.print(STATES[code].expected);
    Serial.print("  |  serial read to PWM write: ");
    Serial.print(pwmWriteUs);
    Serial.println(" us");
    return;
  }

  if (currentState == CALIBRATE_CODE || currentState == FAULT_CODE) {
    showState(millis());
  }
}
