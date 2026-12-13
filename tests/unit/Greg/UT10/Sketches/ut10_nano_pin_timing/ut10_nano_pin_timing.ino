// UT10(b) alternative bench measurement for an Arduino Nano Every.
// USB Serial Monitor, 115200 baud. Send one digit after each READY message.
// Common-cathode RGB LED: D3 red, D5 green, D6 blue, each through 220 ohms.

const uint8_t RED = 1;
const uint8_t GREEN = 2;
const uint8_t BLUE = 4;
const unsigned long LIMIT_US = 50000;
const unsigned long MAX_RX_POLL_GAP_US = 500;
const unsigned long SAMPLE_MARGIN_US = 16;
const unsigned long DISPLAY_MS = 2000;

struct LedState {
  const char* name;
  uint8_t red, green, blue, mask;
};

const LedState STATES[] = {
  {"IDLE",        0,   0, 255, BLUE},
  {"CALIBRATE",   0,   0, 255, BLUE},
  {"SWEEP",       0, 255,   0, GREEN},
  {"PUSH_OUT",    0, 255, 255, GREEN | BLUE},
  {"U_TURN",    255,   0, 255, RED | BLUE},
  {"AVOID",     255, 160,   0, RED | GREEN},
  {"YIELD",     255,  50,   0, RED | GREEN},
  {"E_STOP",    255,   0,   0, RED},
  {"FAULT",     255,   0,   0, RED},
  {"DONE",      255, 255, 255, RED | GREEN | BLUE},
};

const uint8_t STATE_COUNT = sizeof(STATES) / sizeof(STATES[0]);
const uint8_t CALIBRATE = 1;
const uint8_t E_STOP = 7;
const uint8_t FAULT = 8;
const uint8_t DONE = 9;
uint8_t nextCode = 0;
uint8_t passed = 0;
int8_t showing = -1;
bool ready = false;
bool receiverWasEmpty = false;
unsigned long receiverEmptyAt = 0;
unsigned long displayStartedAt = 0;

void setLed(uint8_t red, uint8_t green, uint8_t blue) {
  analogWrite(3, red);
  analogWrite(5, green);
  analogWrite(6, blue);
}

uint8_t readLedPins() {
  // Nano Every mapping: D3 = PF5, D5 = PB2, D6 = PF4.
  // VPORT.IN samples the actual pin, including when PWM drives it.
  const uint8_t portF = VPORTF.IN;
  return (portF & PIN5_bm ? RED : 0) |
         (VPORTB.IN & PIN2_bm ? GREEN : 0) |
         (portF & PIN4_bm ? BLUE : 0);
}

void showState(uint8_t code, unsigned long elapsedMs) {
  const LedState& state = STATES[code];
  if (code == CALIBRATE) {
    const unsigned long phase = elapsedMs % 1000;
    const unsigned long ramp = phase < 500 ? 500 - phase : phase - 500;
    setLed(0, 0, ramp * 255 / 500);
  } else if (code == FAULT) {
    // Start OFF so the transition from solid red to flashing red is immediate.
    setLed(elapsedMs % 200 < 100 ? 0 : 255, 0, 0);
  } else {
    setLed(state.red, state.green, state.blue);
  }
}

void announceReady() {
  ready = true;
  Serial.print("READY: send ");
  Serial.println(nextCode);
}

void measureState(uint8_t code, unsigned long lastEmptyAt) {
  const uint8_t baseline = code == FAULT ? RED : 0;
  const uint8_t expected = code == FAULT ? 0 : STATES[code].mask;
  const bool baselineOk = readLedPins() == baseline;
  ready = false;
  showing = code;
  displayStartedAt = millis();
  showState(code, 0);

  uint8_t seen = 0;
  bool matched = false;
  unsigned long boundUs;
  do {
    const uint8_t sample = readLedPins();
    boundUs = micros() - lastEmptyAt + SAMPLE_MARGIN_US;
    if (sample & ~expected) {
      seen = 0;
    } else {
      seen |= sample;
      // For PWM, each requested channel must have reached HIGH at least once.
      matched = seen == expected;
    }
  } while (!matched && boundUs <= LIMIT_US);

  const bool ok = baselineOk && matched && boundUs <= LIMIT_US;
  if (ok) ++passed;
  ++nextCode;

  Serial.print("Code ");
  Serial.print(code);
  Serial.print(" ");
  Serial.print(STATES[code].name);
  if (!baselineOk) {
    Serial.println(" | FAIL: wrong starting pin level");
  } else if (!matched) {
    Serial.println(" | FAIL: expected pin change not observed within 50 ms");
  } else {
    Serial.print(" | RX complete to pin readback <= ");
    Serial.print(boundUs);
    Serial.println(ok ? " us | PASS" : " us | FAIL");
  }

  if (code == E_STOP) {
    announceReady(); // Keep solid red as the starting level for FAULT.
  } else if (code == DONE) {
    Serial.print("Nano on-board timing: ");
    Serial.print(passed);
    Serial.print("/");
    Serial.println(STATE_COUNT);
  }
}

void setup() {
  pinMode(3, OUTPUT);
  pinMode(5, OUTPUT);
  pinMode(6, OUTPUT);
  setLed(0, 0, 0);
  Serial.begin(115200);
  // The Nano Every USB bridge uses USART3. Poll its receive-complete flag
  // directly while retaining the Arduino Serial driver for transmit.
  USART3.CTRLA &= ~USART_RXCIE_bm;
  Serial.println("UT10 Nano pin timing. Reset the Nano to repeat the sequence.");
  announceReady();
}

void loop() {
  const unsigned long polledAt = micros();
  if (USART3.STATUS & USART_RXCIF_bm) {
    const uint8_t status = USART3.RXDATAH;
    int code = USART3.RXDATAL;
    const bool closelyPolled = receiverWasEmpty &&
                               polledAt - receiverEmptyAt <= MAX_RX_POLL_GAP_US;
    receiverWasEmpty = false;
    if (status & (USART_FERR_bm | USART_BUFOVF_bm | USART_PERR_bm)) {
      Serial.println("Serial receive error. Resend the current code.");
      return;
    }
    if (code == '\r' || code == '\n') return;
    if (code >= '0' && code <= '9') code -= '0';
    if (ready && code == nextCode) {
      if (closelyPolled) measureState(code, receiverEmptyAt);
      else Serial.println("Arrival time uncertain. Resend the current code.");
    }
    return;
  }

  // This timestamp precedes the observation that the receive buffer was empty,
  // so elapsed time from here to observed pin change is an upper bound.
  receiverEmptyAt = polledAt;
  receiverWasEmpty = true;
  if (showing < 0 || showing == E_STOP || showing == DONE) return;

  const unsigned long elapsedMs = millis() - displayStartedAt;
  if (elapsedMs >= DISPLAY_MS) {
    setLed(0, 0, 0);
    showing = -1;
    announceReady();
  } else if (showing == CALIBRATE || showing == FAULT) {
    showState(showing, elapsedMs);
  }
}
