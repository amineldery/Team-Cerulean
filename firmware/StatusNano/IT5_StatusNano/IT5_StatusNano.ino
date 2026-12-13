// IT5 status LED (Nano Every). Copied from Unit Tests/Greg/UT10/Sketches/ut10_nano on 2026-12-09
// (UT10 passed with it). Due IT5.ino sends codes 0-9 on TX1 D18 at 115200, resent every 250 ms.
// SYSC 4805 Team Cerulean - UT10 test rig, Arduino Nano Every side
// Receives the one-byte state code from the Due and shows the state colour on the RGB LED.
// Logs every change to the USB Serial Monitor (115200) as the UT10 record of received codes.
//
// Wiring:
//   RX (D0) <- shifter HV2 (from Due TX1)
//   D3 -> 220 ohm -> LED red, D5 -> 220 ohm -> LED green, D6 -> 220 ohm -> LED blue
//   LED long leg -> GND (common-cathode) or 5V (common-anode)

const bool COMMON_ANODE = false;   // set true if your LED's long leg goes to 5V

// IT5 2026-12-09: on the robot the LED legs are rotated versus the UT10 rig. Observed: the red pin (D3) lit BLUE
// (FAULT flashed blue) and the blue pin (D6) lit GREEN (IDLE showed green), so D5 drives red. Remapped here.
const int PIN_R = 5, PIN_G = 6, PIN_B = 3;
const unsigned long LINK_TIMEOUT_MS = 1000;   // the Due resends at least every 250 ms

const uint8_t NUM_STATES = 10;
const uint8_t CALIBRATE_CODE = 1, FAULT_CODE = 8;
const char* const NAMES[NUM_STATES] = { "IDLE", "CALIBRATE", "SWEEP", "PUSH_OUT", "U_TURN",
                                        "AVOID", "YIELD", "E_STOP", "FAULT", "DONE" };
// Tune yellow and orange by eye if they look too similar on your LED.
const uint8_t COLOURS[NUM_STATES][3] = {
  {0, 0, 255},     // IDLE       solid blue
  {0, 0, 255},     // CALIBRATE  pulsing blue
  {0, 255, 0},     // SWEEP      solid green
  {0, 255, 255},   // PUSH_OUT   cyan
  {255, 0, 255},   // U_TURN     magenta
  {255, 160, 0},   // AVOID      solid yellow
  {255, 50, 0},    // YIELD      orange
  {255, 0, 0},     // E_STOP     solid red
  {255, 0, 0},     // FAULT      fast-flashing red
  {255, 255, 255}, // DONE       solid white
};

int current = -1;     // no state received yet
unsigned long lastByte = 0;
bool linkUp = false;

void setColour(uint8_t r, uint8_t g, uint8_t b) {
  analogWrite(PIN_R, COMMON_ANODE ? 255 - r : r);
  analogWrite(PIN_G, COMMON_ANODE ? 255 - g : g);
  analogWrite(PIN_B, COMMON_ANODE ? 255 - b : b);
}

void showState(unsigned long now) {
  if (current < 0) return;
  const uint8_t* c = COLOURS[current];
  if (current == CALIBRATE_CODE) {            // 1 s triangle wave
    unsigned long t = now % 1000;
    uint8_t level = (t < 500) ? t * 255 / 500 : (1000 - t) * 255 / 500;
    setColour(0, 0, level);
  } else if (current == FAULT_CODE) {         // 5 Hz flash
    setColour((now % 200) < 100 ? 255 : 0, 0, 0);
  } else {
    setColour(c[0], c[1], c[2]);
  }
}

void setup() {
  pinMode(PIN_R, OUTPUT);
  pinMode(PIN_G, OUTPUT);
  pinMode(PIN_B, OUTPUT);
  setColour(0, 0, 0);
  Serial.begin(115200);
  Serial1.begin(115200);
  Serial.println("UT10 Nano ready, waiting for state codes");
}

void loop() {
  unsigned long now = millis();

  while (Serial1.available()) {
    int code = Serial1.read();
    lastByte = now;
    if (!linkUp) { linkUp = true; Serial.println("link up"); }
    if (code >= NUM_STATES) {
      Serial.print("t_ms="); Serial.print(now);
      Serial.print("  INVALID code "); Serial.println(code);
      continue;
    }
    if (code != current) {
      current = code;
      showState(now);       // update the LED before logging so printing cannot add latency
      Serial.print("t_ms="); Serial.print(now);
      Serial.print("  code="); Serial.print(code);
      Serial.print("  "); Serial.println(NAMES[code]);
    }
  }

  if (linkUp && now - lastByte > LINK_TIMEOUT_MS) {
    linkUp = false;
    Serial.println("LINK LOST: no bytes for 1 s");
  }

  showState(now);
}
