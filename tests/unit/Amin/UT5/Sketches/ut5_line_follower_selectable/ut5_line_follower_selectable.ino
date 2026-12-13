// UT5, Arduino Due Programming Port. Serial 115200, New Line.
// IT4 floor logic: D26/D29, HIGH = tape, 12 samples to detect and 3 to clear.
// Sensor inputs only. D13 can mark the first scored tape detection on video.

constexpr uint8_t FIRST_PIN = 24, LAST_PIN = 29, BOTH_SIDES = 3;
constexpr uint32_t SAMPLE_US = 1000, CALIBRATION_MS = 500;
constexpr uint8_t TAPE_SAMPLES = 12, CLEAR_SAMPLES = 3;

struct Channel {
  uint8_t pin;
  bool raw, tape;
  uint8_t streak;
  uint16_t highSamples;
  // The Due compiler is C++11, so give the struct a constructor instead of member initializers.
  Channel(uint8_t p = 0) : pin(p), raw(LOW), tape(false), streak(0), highSamples(0) {}
};

Channel channels[] = {{26}, {29}};
enum class State { Calibrating, Ready, Fault };
State state = State::Calibrating;
uint32_t lastSampleUs = 0, calibrationStartMs = 0, detections = 0;
uint16_t totalSamples = 0;
uint8_t contrastMask = 0;
bool scoring = false, previouslyOnTape = false;

void endScoring() {
  scoring = false;
  digitalWrite(LED_BUILTIN, LOW);
}

void calibrate() {
  state = State::Calibrating;
  endScoring();
  calibrationStartMs = millis();
  totalSamples = 0;
  contrastMask = 0;
  previouslyOnTape = false;
  for (Channel& channel : channels) channel = Channel{channel.pin};
  Serial.println(F("Calibrating selected inputs. Keep both sensors over plain floor."));
}

uint8_t tapeMask() {
  return (channels[0].tape ? 1 : 0) | (channels[1].tape ? 2 : 0);
}

void finishCalibration() {
  for (Channel& channel : channels) {
    const uint16_t lowSamples = totalSamples - channel.highSamples;
    if (lowSamples * 100UL < totalSamples * 95UL) {
      state = State::Fault;
      Serial.print(F("FAULT: selected pin was not consistently LOW on plain floor: D"));
      Serial.println(channel.pin);
      return;
    }
  }
  state = State::Ready;
  Serial.println(F("Floor clear. Present tape to right and left in turn and send t each time."));
}

void sampleLines() {
  const uint32_t nowUs = micros();
  if (nowUs - lastSampleUs < SAMPLE_US) return;
  lastSampleUs = nowUs;
  const uint32_t now = millis();
  if (state == State::Calibrating) {
    ++totalSamples;
    for (Channel& channel : channels) {
      channel.raw = digitalRead(channel.pin) == HIGH;
      channel.highSamples += channel.raw;
    }
    if (now - calibrationStartMs >= CALIBRATION_MS) finishCalibration();
    return;
  }
  if (state == State::Fault) return;

  for (Channel& channel : channels) {
    channel.raw = digitalRead(channel.pin) == HIGH;
    const bool onTape = channel.raw;
    if (onTape == channel.tape) channel.streak = 0;
    else if (++channel.streak >= (onTape ? TAPE_SAMPLES : CLEAR_SAMPLES)) {
      channel.tape = onTape;
      channel.streak = 0;
    }
  }

  const uint8_t mask = tapeMask();
  if (scoring && mask && !previouslyOnTape) {
    const bool first = detections == 0;
    ++detections;
    if (first) digitalWrite(LED_BUILTIN, HIGH);
    Serial.print(nowUs);
    Serial.print(F(" us | TAPE | sides R/L "));
    Serial.print(bool(mask & 1)); Serial.print('/'); Serial.print(bool(mask & 2));
    Serial.print(F(" | count ")); Serial.println(detections);
  }
  previouslyOnTape = mask != 0;
}

void printStatus() {
  for (uint8_t pin = FIRST_PIN; pin <= LAST_PIN; ++pin) {
    Serial.print(F("D")); Serial.print(pin); Serial.print('=');
    Serial.print(digitalRead(pin)); Serial.print(' ');
  }
  Serial.print(F("| selected right D")); Serial.print(channels[0].pin);
  Serial.print(F(" left D")); Serial.print(channels[1].pin);
  Serial.print(F(" | contrast R/L "));
  Serial.print(bool(contrastMask & 1)); Serial.print('/'); Serial.print(bool(contrastMask & 2));
  Serial.print(F(" | state "));
  Serial.print(state == State::Fault ? F("FAULT") :
               state == State::Calibrating ? F("CALIBRATING") : tapeMask() ? F("TAPE") : F("CLEAR"));
  Serial.print(F(" | scoring ")); Serial.print(scoring);
  Serial.print(F(" | detections ")); Serial.println(detections);
}

void handleCommand(const char* command) {
  int right, left;
  char extra;
  if (command[0] == 'w') {
    if (sscanf(command, "w %d %d %c", &right, &left, &extra) != 2 ||
        right < 24 || right > 26 || left < 27 || left > 29) {
      Serial.println(F("Use w <right 24-26> <left 27-29>."));
      return;
    }
    channels[0].pin = right;
    channels[1].pin = left;
    calibrate();
  } else if (strcmp(command, "c") == 0) {
    calibrate();
  } else if (strcmp(command, "r") == 0 || strcmp(command, "s") == 0) {
    printStatus();
  } else if (strcmp(command, "t") == 0) {
    if (state != State::Ready || scoring || !tapeMask()) {
      Serial.println(F("Stop scoring, finish floor calibration, and hold tape under the selected sensor."));
      return;
    }
    contrastMask |= tapeMask();
    printStatus();
  } else if (strcmp(command, "z") == 0) {
    if (state != State::Ready || contrastMask != BOTH_SIDES || tapeMask() ||
        channels[0].raw || channels[1].raw) {
      Serial.println(F("Recording requires both tape contrast checks and a clear floor."));
      return;
    }
    detections = 0;
    previouslyOnTape = false;
    digitalWrite(LED_BUILTIN, LOW);
    scoring = true;
    Serial.println(F("Recording started. D13 marks the first detection."));
  } else if (strcmp(command, "x") == 0) {
    endScoring();
    printStatus();
  } else {
    Serial.println(F("Commands: r/s status, w <right> <left>, c floor, t tape, z start, x finish."));
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_BUILTIN, OUTPUT);
  for (uint8_t pin = FIRST_PIN; pin <= LAST_PIN; ++pin) pinMode(pin, INPUT);
  calibrate();
}

void loop() {
  sampleLines();
  static char command[24];
  static uint8_t length = 0;
  static bool overflow = false;
  if (!Serial.available()) return;
  const char c = Serial.read();
  if (c == '\r' || c == '\n') {
    if (overflow) Serial.println(F("Command too long."));
    else if (length) {
      command[length] = '\0';
      handleCommand(command);
    }
    length = 0;
    overflow = false;
  } else if (length + 1 < sizeof(command)) {
    command[length++] = c;
  } else {
    overflow = true;
  }
}
