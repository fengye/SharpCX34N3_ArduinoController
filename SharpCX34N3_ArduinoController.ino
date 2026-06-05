// Sharp CX34L3 — RGB mod via I2C + EX BUS
// Push button toggles between composite (normal) and RGB input mode.
// Arduino drives EX BUS low to release micom from I2C bus, then writes
// TV processor registers to enable RGB2 input. Second press restores
// composite and releases EX BUS (micom reboots).
//
// Wiring (5-pin debug socket on CX34L3):
//   Socket pin 2 (EX BUS) → Arduino pin 2 (driven LOW to assert, INPUT to release)
//   Socket pin 3 (SDA)    → Arduino A4
//   Socket pin 4 (SCL)    → Arduino A5
//   Socket pin 5 (GND)    → Arduino GND
//   Push button: pin 10 → GND (momentary, non-latching)
//   External LED: pin 11 → 220Ω → LED anode → LED cathode → GND
//
// Procedure:
//   1. Boot TV normally — stable composite picture
//   2. Press button once → Arduino drives EX BUS low, writes RGB registers
//   3. LED indicates result (see patterns below)
//   4. Press button again → Arduino restores composite registers, releases EX BUS
//   5. Micom reboots (5-7 sec blank), TV returns to normal composite operation
//
// IMPORTANT: Do NOT use INPUT_PULLUP on EX BUS pin — it's a 3.3V line.
// Arduino drives LOW (0V) or releases to INPUT (high-Z, 15kΩ pull-up to 3.3V).

// LED patterns (non-blocking, runs in background):
//   EX BUS high (TV original state):  short short short
//   I2C ACK (success):   short short long
//   I2C NACK:            short long long
//   Bus error:           short long  short
//   RGB mode ready:      long long long

#include <Wire.h>

#define TDA9381_ADDR   0x45   // 0x8A >> 1, per datasheet Fig.28
#define EX_BUS_DRIVE   2      // drives EX BUS on TV 5-pin socket
#define TOGGLE_RGB     10     // pushbutton to GND, non-latch
#define EXT_LED_PIN    11     // 220Ohm -> LED anode -> cathode -> GND

#define CTRL0_VAL_ORIG 0x07   // Control 0 (2AH) original, CL3=1, CLx=0
#define CTRL1_VAL_ORIG 0x00   // Control 1 (2BH) original

#define CTRL0_VAL      0x44   // Control 0 (2AH) — IE2=D6 on, CL=4
//#define CTRL0_VAL    0x40   // Control 0 (2AH) — IE2=D6 on, CL0-CL3=0 (Lowest tube drive)
#define CTRL1_VAL      0x00   // Control 1 (2BH) — YUV D2 off (RGB mode)
#define SOUND0_VAL     0x48   // Sound 0   (29H) - AGN=0, SM1=1, SM0=1
#define SOUND1_VAL     0x24   // Sound 1   (2CH) - ADX=1, AVL=1
//#define AVSW0_VAL    0x20   // AV switch 0 (22H) - SVO=1
#define HS_VAL         0x28   // Horizontal shift (09H) - shift right
#define VOL_VAL        0x30   // Normal=0x20, max=0x3f

#define SHORT_PULSE    200
#define LONG_PULSE     1000
#define PULSE_DIM      200
#define PAUSE          1500

// --- Non-blocking LED pattern engine ---

// Pattern definitions: on1, off1, on2, off2, on3, off3, pause
// Each pattern is 7 steps: LED on, LED off, LED on, LED off, LED on, LED off, pause(LED off)
const unsigned int PAT_IDLE[]    = {SHORT_PULSE, PULSE_DIM, SHORT_PULSE, PULSE_DIM, SHORT_PULSE, PULSE_DIM, PAUSE};
const unsigned int PAT_ACK[]     = {SHORT_PULSE, PULSE_DIM, SHORT_PULSE, PULSE_DIM, LONG_PULSE,  PULSE_DIM, PAUSE};
const unsigned int PAT_NACK[]    = {SHORT_PULSE, PULSE_DIM, LONG_PULSE,  PULSE_DIM, LONG_PULSE,  PULSE_DIM, PAUSE};
const unsigned int PAT_BUSERR[]  = {SHORT_PULSE, PULSE_DIM, LONG_PULSE,  PULSE_DIM, SHORT_PULSE, PULSE_DIM, PAUSE};
const unsigned int PAT_READY[]   = {LONG_PULSE,  PULSE_DIM, LONG_PULSE,  PULSE_DIM, LONG_PULSE,  PULSE_DIM, PAUSE};

#define PAT_LEN 7

const unsigned int* currentPattern = PAT_IDLE;
uint8_t patternStep = 0;
unsigned long stepTimer = 0;

void setPattern(const unsigned int* pat) {
  if (pat == currentPattern) return;  // avoid restarting same pattern
  currentPattern = pat;
  patternStep = 0;
  stepTimer = millis();
  // Start first step immediately
  digitalWrite(LED_BUILTIN, HIGH);
  digitalWrite(EXT_LED_PIN, HIGH);
}

void updateLED() {
  if (millis() - stepTimer < currentPattern[patternStep]) return;

  stepTimer = millis();
  patternStep++;
  if (patternStep >= PAT_LEN) patternStep = 0;

  // Even steps (0,2,4) = LED on, odd steps (1,3,5) and pause (6) = LED off
  bool on = (patternStep % 2 == 0) && (patternStep < 6);
  digitalWrite(LED_BUILTIN, on ? HIGH : LOW);
  digitalWrite(EXT_LED_PIN, on ? HIGH : LOW);
}

// --- I2C management ---

uint8_t i2c_enabled = 0;
uint8_t arduino_ctrl_i2c = 0;
uint8_t rgb_mode_set = 0;
uint8_t last_error = 0;
uint8_t prev_button = HIGH;

void startI2C() {
  if (!i2c_enabled) {
    Wire.begin();
    i2c_enabled = true;
  }
}

void stopI2C() {
  if (i2c_enabled) {
    // Restore composite register values before releasing
    Wire.beginTransmission(TDA9381_ADDR);
    Wire.write(0x2B);
    Wire.write(CTRL1_VAL_ORIG);
    Wire.endTransmission();

    Wire.beginTransmission(TDA9381_ADDR);
    Wire.write(0x2A);
    Wire.write(CTRL0_VAL_ORIG);
    Wire.endTransmission();

    Wire.end();
    i2c_enabled = false;
  }
}

// --- Setup ---

void setup() {
  Serial.begin(9600);
  arduino_ctrl_i2c = false;

  // Safety: all pins OUTPUT LOW to avoid driving voltage into TV
  for (int i = 0; i <= 13; i++) {
    pinMode(i, OUTPUT);
    digitalWrite(i, LOW);
  }
  for (int i = A0; i <= A3; i++) {
    pinMode(i, OUTPUT);
    digitalWrite(i, LOW);
  }

  // Override specific pins
  pinMode(EX_BUS_DRIVE, INPUT);       // high-Z, no pull-up (3.3V line)
  pinMode(TOGGLE_RGB, INPUT_PULLUP);  // button to GND
  pinMode(EXT_LED_PIN, OUTPUT);

  prev_button = HIGH;
  setPattern(PAT_IDLE);
  stepTimer = millis();

  Serial.print("Setup finished\n");
}

// --- Main loop ---

void loop() {
  // Always update LED — never blocks
  updateLED();

  // Check button (edge detect: HIGH → LOW)
  uint8_t btn = digitalRead(TOGGLE_RGB);
  bool toggled = false;

  if (prev_button == HIGH && btn == LOW) {
    delay(50);  // debounce (short — only blocks 50ms)
    if (digitalRead(TOGGLE_RGB) == LOW) {
      arduino_ctrl_i2c = !arduino_ctrl_i2c;
      toggled = true;
      Serial.print("Toggled!\n");
    }
  }
  prev_button = btn;

  // Handle state changes
  if (toggled || last_error != 0) {
    if (arduino_ctrl_i2c) {
      Serial.print("Arduino has the control!\n");

      // Drive EX BUS low
      pinMode(EX_BUS_DRIVE, OUTPUT);
      digitalWrite(EX_BUS_DRIVE, LOW);
      delay(250);  // let micom release bus

      startI2C();

      if (!rgb_mode_set) {
        Serial.print("Write to registers via I2C\n");

        Wire.beginTransmission(TDA9381_ADDR);
        Wire.write(0x2B);
        Wire.write(CTRL1_VAL);
        uint8_t r1 = Wire.endTransmission();

        Wire.beginTransmission(TDA9381_ADDR);
        Wire.write(0x2A);
        Wire.write(CTRL0_VAL);
        uint8_t r2 = Wire.endTransmission();

        Wire.beginTransmission(TDA9381_ADDR);
        Wire.write(0x29);
        Wire.write(SOUND0_VAL);
        uint8_t s0 = Wire.endTransmission();

        Wire.beginTransmission(TDA9381_ADDR);
        Wire.write(0x2C);
        Wire.write(SOUND1_VAL);
        uint8_t s1 = Wire.endTransmission();

        Wire.beginTransmission(TDA9381_ADDR);
        Wire.write(0x09);
        Wire.write(HS_VAL);
        uint8_t hs = Wire.endTransmission();

        Wire.beginTransmission(TDA9381_ADDR);
        Wire.write(0x1F);
        Wire.write(VOL_VAL);
        uint8_t vol = Wire.endTransmission();

        if (r1 == 0 && r2 == 0 && s0 == 0 && s1 == 0 && hs == 0 && vol == 0) {
          Serial.print("Writing successful\n");
          setPattern(PAT_ACK);
          rgb_mode_set = true;
          last_error = 0;
        } else if (r1 == 2 || r1 == 3 || r2 == 2 || r2 == 3 ||
                   s0 == 2 || s0 == 3 || s1 == 2 || s1 == 3 ||
                   hs == 2 || hs == 3 || vol == 2 || vol == 3) {
          Serial.print("Writing failed (NACK)\n");
          setPattern(PAT_NACK);
          rgb_mode_set = false;
          last_error = 1;
        } else {
          Serial.print("I2C bus error\n");
          setPattern(PAT_BUSERR);
          rgb_mode_set = false;
          last_error = 2;
        }
      }
    } else {
      Serial.print("Micom has the control!\n");
      pinMode(EX_BUS_DRIVE, INPUT);  // release EX BUS, NO PULL UP
      stopI2C();
      rgb_mode_set = false;
      last_error = 0;
      setPattern(PAT_IDLE);
    }
  }

  // After successful ACK blink, transition to steady READY pattern
  // (ACK pattern plays once, then switches to READY)
  if (rgb_mode_set && currentPattern == PAT_ACK && patternStep == 0 && millis() - stepTimer < 50) {
    // ACK pattern just wrapped around — switch to READY
    setPattern(PAT_READY);
    Serial.print("TV RGB state ready\n");
  }

  // In idle state, ensure EX BUS is released
  if (!arduino_ctrl_i2c && !toggled && last_error == 0) {
    pinMode(EX_BUS_DRIVE, INPUT);  // redundant but safe
  }
}
