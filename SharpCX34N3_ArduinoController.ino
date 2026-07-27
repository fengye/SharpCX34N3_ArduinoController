// Sharp CX34N3 — I2C RGB mod with OLED menu
// Combines input_test (SSD1306 + joystick + buzzer UI) with
// sharp_cx34_ex_bus_poc (EX BUS + TDA9381 register writes).
//
// Two separate buttons — do not confuse:
//   RGB TOGGLE button (D10): original momentary button. Each press toggles
//     between COMPOSITE and RGB mode. Arduino asserts EX BUS (D2 LOW) on
//     RGB, releases it (D2 INPUT) on composite.
//   JOYSTICK button (D7): integrated push button on the joystick module
//     (PS5 joystick part). Confirms the current menu value -> sends to I2C.
//     Only active in RGB mode.
//
// IMPORTANT — EX BUS rules (validated on hardware):
//   - EX BUS must NOT be driven low during Arduino boot, not even briefly.
//     Doing so glitches the TV or prevents it booting.
//   - Releasing EX BUS reboots the micom, and may also power-cut the
//     Arduino itself (acceptable: Arduino reboots into the quiet
//     composite state and waits for the toggle button).
//   - EX BUS is only asserted when the user presses the RGB toggle button.
//
// IMPORTANT — shared I2C bus:
// The SSD1306 (0x3C) and the TV processor (0x45) share the Arduino's only
// hardware I2C bus (A4/A5), which is also the TV micom's tuner bus.
////////////////////////////////////////////////
// LIKELY FAULTY MICOM OR FIRMWARE BUG
// ON CX34L3 THE 5V PULL UP WILL DISAPPEAR AFTER EX_BUS IS PULLED TO LOW
// THIS HAPPENS ON SDA ONLY, SCL IS FINE. AFTER FAILED TO FIND A REASON,
// AN ADDITIONAL 2.2K PULL UP RESISTOR IS ADDED TO SDA INSIDE THE ARDUINO BOX
// THIS CAN BE A MICOM BEING FAULTY, A FIRMWARE BUG THAT SINKS THE SDA WHEN RESPONDING EX_BUS
// OR SIMPLY SOME RESIDUAL BETWEEN EX_BUS AND SDA LINE CAUSING CONTINUITY.
// THIS WAS ACTING A HSEISENBURG TO ME.
////////////////////////////////////////////////
////////////////////////////////////////////////
//   COMPOSITE mode: micom is bus master -> Arduino generates NO I2C traffic
//                   at all. The OLED stays OFF/static. Wire is never begun.
//   RGB mode:       EX BUS LOW -> micom released the bus -> Arduino is sole
//                   master -> OLED init/updates + TV register writes safe.
// The OLED is therefore initialized lazily, on the FIRST entry into RGB
// mode — nothing is shown on it before that.
//
// Wiring:
//   TV 5-pin debug socket:
//     Pin 2 (EX BUS) -> Arduino D2 (OUTPUT LOW = assert, INPUT = release;
//                       3.3V line, NEVER drive HIGH, NEVER INPUT_PULLUP)
//     Pin 3 (SDA)    -> Arduino A4 (shared with SSD1306)
//     Pin 4 (SCL)    -> Arduino A5 (shared with SSD1306)
//     Pin 5 (GND)    -> Arduino GND
//   SSD1306 OLED: I2C addr 0x3C on A4/A5
//   RGB toggle button: D10 -> GND (momentary, INPUT_PULLUP)
//   Joystick: X -> A0, Y -> A1, push button -> D7 (100pF hard debounced,
//             external pull-up)
//   Buzzer: D12
//   External LED: D11 -> 220 Ohm -> LED anode -> LED cathode -> GND
//                 (mirrors LED_BUILTIN)
//
// Controls:
//   D10 short press            -> toggle COMPOSITE <-> RGB mode
//   RGB mode only:
//     Joystick X               -> select menu item
//     Joystick Y               -> adjust value (local only, not yet sent)
//     Joystick button (D7)     -> submit current menu value via I2C
//
// LED patterns (non-blocking, built-in + external LED together):
//   Composite mode (idle):  short short short
//   I2C ACK (success):      short short long, then transitions to READY
//   I2C NACK:               short long  long
//   Bus error:              short long  short
//   RGB mode ready:         long  long  long

#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Wire.h>

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64

#define TRIALCANVAS_WIDTH 126
#define TRIALCANVAS_HEIGHT 62
#define TRIALCANVAS_BOUND_RIGHT (188)
#define TRIALCANVAS_BOUND_BOTTOM (314)
#define TRIALCANVAS_BOUND (376)

#define INDENT (4)

#define DIM_TIME (2500)
#define SCREENSAVER_TIME (30000)
#define OLED_OFF_TIME (60000UL)   // idle ms before the OLED panel turns fully off (burn-in)

// Turn it on when the screen arrives
#define USE_SSD1306 (0)

#if !USE_SSD1306
bool wire_initialized = false;
#endif

// When defined: minimize I2C traffic from the OLED on the shared TV bus.
// The screen is redrawn + pushed ONLY when something changes (menu move, value
// change, mode/submit) — no per-loop full-frame write (~1KB each at 100kHz),
// no trails animation, no per-loop dim command churn. Continuous SSD1306 frame
// updates flood the micom's bus and destabilize it; this keeps the bus quiet.
// Comment out to restore the full animated UI (fine on an isolated bench bus).
#define REDUCED_I2C_BUS

#define OLED_RESET     -1
#define SCREEN_ADDRESS 0x3C
#if USE_SSD1306
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET, 100000UL, 100000UL); // try 100kHz
#endif

#define JOY_BUTTON_PIN (7)    // joystick integrated push button, 100pF hard debounced
#define X_AXIS_PIN (A0)
#define Y_AXIS_PIN (A1)
#define RGB_TOGGLE_PIN (9)   // dedicated momentary button, toggles RGB/composite, hard debounced, external pulled up. Used to be pin 10 and internal pulled up, but somehow that pin gives ghost push and failed to find a reason
#define EXT_LED_PIN (11)      // 220 Ohm -> LED anode -> cathode -> GND
#define BUZZER_PIN (12)
#define EX_BUS_DRIVE (2)      // EX BUS: OUTPUT LOW or INPUT only, 3.3V line

#define TDA9381_ADDR  0x45    // 0x8A >> 1, per datasheet Fig.28

#define EX_BUS_SETTLE_MS   (3500) // 3.5 seconds!

// TDA9381 register values (from validated sharp_cx34_ex_bus_poc)
#define REG_CTRL1     0x2B
#define REG_CTRL0     0x2A
#define REG_SOUND0    0x29
#define REG_SOUND1    0x2C

#define CTRL1_VAL      0x00   // Control 1 (2BH) — YUV D2 = 0 (RGB mode)
#define SOUND0_VAL     0x48   // Sound 0   (29H) — AGN=0, SM1=1, SM0=1
#define SOUND1_VAL     0x24   // Sound 1   (2CH) — ADX=1, AVL=1
#define CTRL0_VAL_ORIG 0x07   // Control 0 (2AH) composite original, CL3=1, CLx=0
#define CTRL1_VAL_ORIG 0x00   // Control 1 (2BH) composite original

// (removed unused V_REF / R_BITS / ADC_STEPS floats — saved RAM + float init)

#define TONE_SILENT (-1)
#define TONE_TURN_ON (1)
#define TONE_TURN_OFF (2)
#define TONE_MAIN_ON (3)
#define TONE_MAIN_OFF (4)
#define TONE_ERROR    (5)
#define TONE_INIT     (6) // only used when setup() finished

#define X_AXIS_NEUTRAL  (445)
#define X_AXIS_DEADZONE (150)
#define Y_AXIS_NEUTRAL  (290)   // synced from input_test (Y drift recalibration)
#define Y_AXIS_DEADZONE (50)    // Y's deadzone is tricky

#define X_AXIS_ID (0)
#define Y_AXIS_ID (1)


// --- Mode state ---

enum TV_MODE
{
  MODE_COMPOSITE = 0,
  MODE_RGB
};

uint8_t tv_mode = MODE_COMPOSITE;
bool oled_initialized = false;
bool oled_dirty = true;     // redraw requested; REDUCED_I2C_BUS pushes a frame only when set
bool oled_dimmed = false;   // last dim state, to avoid resending dim commands every loop
bool oled_off = false;      // panel turned fully off (screensaver); woken by joystick

// --- Non-blocking LED pattern engine (built-in + external LED) ---

#define SHORT_PULSE    200
#define LONG_PULSE     1000
#define PULSE_DIM      200
#define PAUSE          1500

// Pattern definitions: on1, off1, on2, off2, on3, off3, pause.
// PROGMEM keeps these in flash (not RAM); read with pgm_read_word in updateLED.
const unsigned int PAT_IDLE[]   PROGMEM = {SHORT_PULSE, PULSE_DIM, SHORT_PULSE, PULSE_DIM, SHORT_PULSE, PULSE_DIM, PAUSE};
const unsigned int PAT_ACK[]    PROGMEM = {SHORT_PULSE, PULSE_DIM, SHORT_PULSE, PULSE_DIM, LONG_PULSE,  PULSE_DIM, PAUSE};
const unsigned int PAT_NACK[]   PROGMEM = {SHORT_PULSE, PULSE_DIM, LONG_PULSE,  PULSE_DIM, LONG_PULSE,  PULSE_DIM, PAUSE};
const unsigned int PAT_BUSERR[] PROGMEM = {SHORT_PULSE, PULSE_DIM, LONG_PULSE,  PULSE_DIM, SHORT_PULSE, PULSE_DIM, PAUSE};
const unsigned int PAT_READY[]  PROGMEM = {LONG_PULSE,  PULSE_DIM, LONG_PULSE,  PULSE_DIM, LONG_PULSE,  PULSE_DIM, PAUSE};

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
  // currentPattern points into a PROGMEM array — read the step value from flash
  if (millis() - stepTimer < pgm_read_word(&currentPattern[patternStep])) return;

  stepTimer = millis();
  patternStep++;
  if (patternStep >= PAT_LEN) {
    patternStep = 0;
    // ACK pattern plays once, then settles into READY
    if (currentPattern == PAT_ACK) {
      currentPattern = PAT_READY;
    }
  }

  // Even steps (0,2,4) = LED on, odd steps (1,3,5) and pause (6) = LED off
  bool on = (patternStep % 2 == 0) && (patternStep < 6);
  digitalWrite(LED_BUILTIN, on ? HIGH : LOW);
  digitalWrite(EXT_LED_PIN, on ? HIGH : LOW);
}

// Last nonzero Wire.endTransmission() result, to tell NACK from bus error.
// 2 = address NACK, 3 = data NACK, others = bus error.
uint8_t last_i2c_result = 0;

void setFailurePattern() {
  if (last_i2c_result == 2 || last_i2c_result == 3) {
    setPattern(PAT_NACK);
  } else {
    setPattern(PAT_BUSERR);
  }
}

uint8_t last_joy_button_read = HIGH;
uint8_t last_toggle_read = HIGH;
unsigned long lastActiveTime = millis();
int last_axis_raw[2] = {X_AXIS_NEUTRAL, Y_AXIS_NEUTRAL};
int last_axis_digital[2] = {0, 0};
int AXIS_NEUTRAL[2] = {X_AXIS_NEUTRAL, Y_AXIS_NEUTRAL};
int AXIS_DEADZONE[2] = {X_AXIS_DEADZONE, Y_AXIS_DEADZONE};

enum USER_MENU_ID
{
  MENU_RGB_YUV = 0,
  MENU_BRIGHTNESS,
  MENU_CONTRAST,
  MENU_SATURATION,
  MENU_VOLUME,
  MENU_HPOS,
  MENU_VPOS,
  MENU_TUBEDRV,
  MENU_COUNT
};

uint8_t USER_MENU_REGISTER_ADDRESS[MENU_COUNT] =
{
  0x2B, // Control-1, IVG, YUV, HBL
  0x1B, // Brightness
  0x1D, // Contrast
  0x1C, // Saturation
  0x1F, // Volume
  0x09, // H-POS
  0x12, // V-POS
  0x2A, // Control-0, IE2 and Tube Drive
};

// Menu labels live in flash (via F()) instead of RAM string tables, to free
// SRAM for the SSD1306 1KB framebuffer. Replaces USER_MENU_STRINGS[] /
// USER_MENU_STRINGS2[] (~106 bytes of RAM as pointer arrays + chars).
const __FlashStringHelper* menu_label(uint8_t i)
{
  switch (i)
  {
    case MENU_RGB_YUV:    return F("RGB/YUV");
    case MENU_BRIGHTNESS: return F("BRIGHTNESS");
    case MENU_CONTRAST:   return F("CONTRAST");
    case MENU_SATURATION: return F("SATURATION");
    case MENU_VOLUME:     return F("VOLUME");
    case MENU_HPOS:       return F("H-POS");
    case MENU_VPOS:       return F("V-POS");
    case MENU_TUBEDRV:    return F("TUBE DRIVE");
  }
  return F("");
}

const __FlashStringHelper* menu_label2(uint8_t i)
{
  return (i == MENU_TUBEDRV) ? F("SET WITH CARE") : F("");
}

uint8_t USER_MENU_INIT_VALUE[MENU_COUNT] = {
  0x00, // D2 bit RGB=0, YUV=1
  0x1D, // Brightness = 0b011101
  0x1E, // Contrast = 0b011110
  0x20, // Saturation = 0b100000
  0x30, // Volume = 0b110000, slightly louder
  0x29, // H-Pos = 0b101001, slightly to the right (DC 240p test suite: 40, SS: 43, find a middle ground)
  //0x27, // V-Pos = 0b100111 (DC 240p test suite)
  0x17, // V-Pos = 0b010111 (CX34L3 set, MD1 240p test suite)
  0x05  // CL3=0, CL2=1, CL1=0, CL0=1 = 0b0101, roughly 50+3.5*5=67.5V, according to CX34L3's service manual, CDL ADJUST = (7 FOR 21") and (5 FOR 14")
};

uint8_t user_menu_curr_val[MENU_COUNT];
uint8_t user_menu_confirmed_val[MENU_COUNT];

uint8_t USER_MENU_MIN_VALUE[MENU_COUNT] = {
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};

uint8_t USER_MENU_MAX_VALUE[MENU_COUNT] = {
  0x04, 
  0x3F, 
  0x3F, 
  0x3F, 
  0x3F, 
  0x3F, 
  0x3F, 
  0x05 // according to CX34L3's service manual, CDL ADJUST = (7 FOR 21") and (5 FOR 14")
};

uint8_t USER_MENU_VALUE_INCR[MENU_COUNT] = {
  0x04, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01
};

int8_t curr_menu_selection = 0;

// --- Axis helpers ---

bool is_axis_neutral(int axis_id, int axis_analog_reading)
{
  return abs(axis_analog_reading - AXIS_NEUTRAL[axis_id]) < AXIS_DEADZONE[axis_id];
}

int8_t get_axis_digital_reading(int axis_id, int axis_analog_reading)
{
  if (is_axis_neutral(axis_id, axis_analog_reading))
  {
    return 0;
  }

  return (axis_analog_reading - AXIS_NEUTRAL[axis_id]) - AXIS_DEADZONE[axis_id] >= 0 ? 1 : -1;
}

void update_axis()
{
  last_axis_raw[X_AXIS_ID] = analogRead(X_AXIS_PIN);
  last_axis_raw[Y_AXIS_ID] = analogRead(Y_AXIS_PIN);
}

// Auto-calibrate the Y neutral by averaging samples at startup (stick assumed
// at rest), instead of a fixed constant. The Y pot drifts, so a hardcoded
// neutral eventually falls outside the resting value and causes phantom moves.
// Call once in setup() while the joystick is untouched.
#define Y_CAL_SAMPLES 64
void calibrate_y_neutral()
{
  analogRead(Y_AXIS_PIN);             // throwaway read — let the ADC mux settle
  long sum = 0;
  for (uint8_t i = 0; i < Y_CAL_SAMPLES; i++)
  {
    sum += analogRead(Y_AXIS_PIN);
    delay(2);                         // spread samples over ~128 ms to average noise
  }
  AXIS_NEUTRAL[Y_AXIS_ID] = (int)(sum / Y_CAL_SAMPLES);
  last_axis_raw[Y_AXIS_ID] = AXIS_NEUTRAL[Y_AXIS_ID];
  Serial.print(F("Y neutral calibrated to "));
  Serial.println(AXIS_NEUTRAL[Y_AXIS_ID]);
}

extern void play_buzzer(int tone_id);

// --- I2C to TV processor ---

bool send_micom_i2c(uint8_t address, int value)
{
  Serial.print(F("Write to address: 0x"));
  Serial.print(address, HEX);
  Serial.print(F(" Value=0x"));
  Serial.print(value, HEX);

  Wire.beginTransmission(TDA9381_ADDR);
  
  Wire.write(address);
  Wire.write((uint8_t)value);
  uint8_t result = Wire.endTransmission();
  if (result != 0) last_i2c_result = result;

  Serial.print(F(" Result="));
  Serial.println(result);
  return result == 0;
}

int prepare_value_for_submission(int value, int menu_selection)
{
  if (menu_selection == MENU_TUBEDRV)
  {
    // Control-0 (2AH): keep IE2 (D6) set alongside CL bits, or RGB2 dies
    return (value | 0x40);
  }
  else
  {
    return value;
  }
}

// Write the full RGB register set. Returns true if every write ACKed.
bool write_rgb_registers()
{
  bool ok = true;

  // Order matters: CTRL1 first (RGB/YUV), then CTRL0 (IE2 on).
  // Apply the confirmed RGB/YUV menu setting (0x00 RGB / 0x04 YUV) so the
  // choice persists across composite<->RGB toggles, like TUBEDRV below.
  ok &= send_micom_i2c(REG_CTRL1, user_menu_confirmed_val[MENU_RGB_YUV]);
  ok &= send_micom_i2c(REG_CTRL0, prepare_value_for_submission(user_menu_confirmed_val[MENU_TUBEDRV], MENU_TUBEDRV));
  ok &= send_micom_i2c(REG_SOUND0, SOUND0_VAL);
  ok &= send_micom_i2c(REG_SOUND1, SOUND1_VAL);

  // Picture adjustment registers at their confirmed values
  ok &= send_micom_i2c(USER_MENU_REGISTER_ADDRESS[MENU_BRIGHTNESS], user_menu_confirmed_val[MENU_BRIGHTNESS]);
  ok &= send_micom_i2c(USER_MENU_REGISTER_ADDRESS[MENU_CONTRAST],   user_menu_confirmed_val[MENU_CONTRAST]);
  ok &= send_micom_i2c(USER_MENU_REGISTER_ADDRESS[MENU_SATURATION], user_menu_confirmed_val[MENU_SATURATION]);
  ok &= send_micom_i2c(USER_MENU_REGISTER_ADDRESS[MENU_VOLUME],     user_menu_confirmed_val[MENU_VOLUME]);
  ok &= send_micom_i2c(USER_MENU_REGISTER_ADDRESS[MENU_HPOS],       user_menu_confirmed_val[MENU_HPOS]);
  ok &= send_micom_i2c(USER_MENU_REGISTER_ADDRESS[MENU_VPOS],       user_menu_confirmed_val[MENU_VPOS]);

  return ok;
}

// Restore composite register values before handing the bus back to the micom.
// Belt and braces: the micom reboot on EX BUS release reinitializes registers
// anyway, but restoring first means no glitch frame if the reboot is slow.
bool write_composite_registers()
{
  bool ok = true;
  ok &= send_micom_i2c(REG_CTRL1, CTRL1_VAL_ORIG);
  ok &= send_micom_i2c(REG_CTRL0, CTRL0_VAL_ORIG);
  return ok;
}

// --- Display screens (all guarded: no-op until OLED initialized) ---

void show_success_msg()
{
  if (!oled_initialized) return;
#if USE_SSD1306
  display.clearDisplay();
  display.setTextSize(2);
  display.setCursor(20, 26);
  display.print(F("SUCCESS!"));
  display.display();
#endif
}

void show_failure_msg()
{
  if (!oled_initialized) return;
#if USE_SSD1306
  display.clearDisplay();
  display.setTextSize(2);
  display.setCursor(28, 26);
  display.print(F("FAILED!"));
  display.display();
#endif
}

void show_splash_wait(int ms)
{
  if (!oled_initialized) return;
#if USE_SSD1306
  display.clearDisplay();
  display.setTextSize(2);
  display.setCursor(32, 8);
  display.print(F("SHARP"));
  display.setCursor(28, 26);
  display.print(F("CX34N3"));
  display.setCursor(4, 44);
  display.print(F("I2C RGBMOD"));
  display.display();
  delay(ms);
#endif
}

void draw_composite_screen()
{
#if USE_SSD1306
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(2);
  display.setCursor(INDENT, 8);
  display.print(F("COMPOSITE"));
  display.setTextSize(1);
  display.setCursor(INDENT, 32);
  display.print(F("RGB button toggles"));
  display.setCursor(INDENT, 42);
  display.print(F("RGB mode"));
#endif
}

void draw_progress_bar(int x, int y, int width, int height, int min_val, int max_val, int curr_val)
{
#if USE_SSD1306
  display.setTextSize(1);
  display.drawRect(x, y, width, height, SSD1306_WHITE);

  int curr_val_width = (int)(float(curr_val - min_val) / float(max_val - min_val) * width);
  display.fillRect(x, y, curr_val_width, height, SSD1306_WHITE);
  display.setCursor(x, y + height + 4);
  display.print(min_val);
  display.setCursor(x + width - 8, y + height + 4);
  display.print(max_val);
  display.setCursor(x + width/2 - 4, y + height + 4);
  display.print(curr_val);
#endif
}

void draw_user_menu()
{
#if USE_SSD1306
  display.setTextSize(2);

  uint8_t line = 8;
  display.setCursor(INDENT, line);
  display.print(menu_label(curr_menu_selection));
  line = 24;
  display.setCursor(INDENT, line);
  display.print(menu_label2(curr_menu_selection));

  line = 40;
  draw_progress_bar(INDENT, line, 120, 8, USER_MENU_MIN_VALUE[curr_menu_selection], USER_MENU_MAX_VALUE[curr_menu_selection], user_menu_curr_val[curr_menu_selection]);
#endif
}

void clear_display_center()
{
#if USE_SSD1306
  // do not clear the trails
  display.fillRect(2, 2, SCREEN_WIDTH-4, SCREEN_HEIGHT-4, SSD1306_BLACK);
#endif
}

// --- Mode transitions ---

// Lazy OLED init: only callable while Arduino owns the bus (EX BUS low).
// Returns true if the display is usable. A failed OLED is not fatal — the
// RGB register writes matter more; buzzer gives the feedback instead.
bool init_display_once()
{
#if USE_SSD1306
  if (oled_initialized) return true;

  // display.begin() calls Wire.begin()
  if (!display.begin(SSD1306_SWITCHCAPVCC, SCREEN_ADDRESS)) {
    Serial.println(F("SSD1306 allocation failed"));
    Wire.begin();  // display.begin failed but we still need Wire for the TV
    return false;
  }

  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  oled_initialized = true;
  Serial.println(F("Init SSD1306 completed"));
  return true;
#else
  return false;
#endif
}

// COMPOSITE -> RGB: assert EX BUS, take the bus, init OLED (first time),
// write registers.
bool enter_rgb_mode()
{
  Serial.println(F("Entering RGB mode"));
  play_buzzer(TONE_TURN_ON); // give a audible hint before the long wait for EX_BUS_SETTLE_MS

  pinMode(EX_BUS_DRIVE, OUTPUT);
  digitalWrite(EX_BUS_DRIVE, LOW); // <--THIS WILL CAUSE THE ARDUINO RESET?!?!
  delay(EX_BUS_SETTLE_MS);   // let micom finish any transaction and release

#if USE_SSD1306
  bool first_init = !oled_initialized;
  init_display_once();
  if (first_init)
  {
    show_splash_wait(1000);
  }
#else

  // TESTTEST: for now just pull EX_BUS low and see if the i2c drive sags
  if (!wire_initialized)
  {
    Wire.begin();                                                                                                                                                                                                                                                                                                                                                                                                                                                                                       
    Wire.setWireTimeout(2500*1000, false);
    Serial.println(F("Wire timeout=2.5s"));
    wire_initialized = true;
  }
#endif

  return write_rgb_registers();
}

// RGB -> COMPOSITE: restore registers, leave a static screen on the OLED,
// release EX BUS. After this returns, NO I2C traffic allowed (micom is bus
// master). Micom reboots (5-7s) and the Arduino itself may power-cut and
// reboot — both are expected.
void exit_rgb_mode()
{
  Serial.println(F("Exiting RGB mode"));

  write_composite_registers();

#if USE_SSD1306
  if (oled_initialized)
  {
    // Wake the panel first in case the screensaver turned it off, so the
    // composite screen actually shows.
    if (oled_off)
    {
      display.ssd1306_command(SSD1306_DISPLAYON);
      oled_off = false;
    }
    // Last display update before going silent on the bus
    display.clearDisplay();
    draw_composite_screen();
    display.display();
    display.dim(true);
    oled_dimmed = true;
  }
#endif

  pinMode(EX_BUS_DRIVE, INPUT);  // release, NO PULL-UP (3.3V line)
}

// --- Buzzer ---

void play_buzzer(int tone_id)
{
  if (tone_id == TONE_MAIN_ON)
  {
    tone(BUZZER_PIN, 523);
    delay(200);
    noTone(BUZZER_PIN);
    delay(20);
    tone(BUZZER_PIN, 659);
    delay(200);
    noTone(BUZZER_PIN);
    delay(20);
    tone(BUZZER_PIN, 784);
    delay(200);
    noTone(BUZZER_PIN);
    delay(20);
    tone(BUZZER_PIN, 1047);
    delay(200);
    noTone(BUZZER_PIN);
  }
  else if (tone_id == TONE_MAIN_OFF)
  {
    tone(BUZZER_PIN, 1047);
    delay(200);
    noTone(BUZZER_PIN);
    delay(20);
    tone(BUZZER_PIN, 784);
    delay(200);
    noTone(BUZZER_PIN);
    delay(20);
    tone(BUZZER_PIN, 659);
    delay(200);
    noTone(BUZZER_PIN);
    delay(20);
    tone(BUZZER_PIN, 523);
    delay(200);
    noTone(BUZZER_PIN);
  }
  else if (tone_id == TONE_TURN_ON)
  {
    tone(BUZZER_PIN, 440);
    delay(50);
    noTone(BUZZER_PIN);
    delay(20);
    tone(BUZZER_PIN, 880);
    delay(50);
    noTone(BUZZER_PIN);
  }
  else if (tone_id == TONE_TURN_OFF)
  {
    tone(BUZZER_PIN, 880);
    delay(50);
    noTone(BUZZER_PIN);
    delay(20);
    tone(BUZZER_PIN, 440);
    delay(50);
    noTone(BUZZER_PIN);
  }
  else if (tone_id == TONE_ERROR)
  {
    tone(BUZZER_PIN, 150);
    delay(80);
    noTone(BUZZER_PIN);
    delay(40);
    tone(BUZZER_PIN, 150);
    delay(80);
    noTone(BUZZER_PIN);
  }
  else if (tone_id == TONE_INIT)
  {
    tone(BUZZER_PIN, 880);
    delay(50);
    noTone(BUZZER_PIN);
    delay(20);
    tone(BUZZER_PIN, 880);
    delay(50);
    noTone(BUZZER_PIN);
  }
}

void update_active_timer()
{
  lastActiveTime = millis();
}

// --- RGB toggle button (D10, original momentary button) ---

void detect_toggle_activity()
{
  uint8_t toggleRead = digitalRead(RGB_TOGGLE_PIN);

  if (last_toggle_read == HIGH && toggleRead == LOW)
  {
    if (digitalRead(RGB_TOGGLE_PIN) == LOW)
    {
      if (tv_mode == MODE_COMPOSITE)
      {
        last_i2c_result = 0;
        if (enter_rgb_mode())
        {
          tv_mode = MODE_RGB;
          setPattern(PAT_ACK);  // plays once, then settles into READY
          show_success_msg();
          play_buzzer(TONE_MAIN_ON);
          oled_dirty = true;    // draw the menu on next loop
        }
        else
        {
          // Writes NACKed — show failure, then hand the bus back
          setFailurePattern();
          show_failure_msg();
          play_buzzer(TONE_ERROR);
          delay(1000);
          //exit_rgb_mode();
          tv_mode = MODE_COMPOSITE;
        }
      }
      else
      {
        play_buzzer(TONE_MAIN_OFF);  // beep first; after release, no display updates
        //exit_rgb_mode();
        tv_mode = MODE_COMPOSITE;
        setPattern(PAT_IDLE);
      }

      update_active_timer();
    }
  }

  last_toggle_read = toggleRead;
}

// --- Joystick button (D7) — menu confirm, RGB mode only ---

void on_joy_button_pushed()
{
  update_active_timer();

  int value = user_menu_curr_val[curr_menu_selection];
  value = prepare_value_for_submission(value, curr_menu_selection);

  last_i2c_result = 0;
  if (send_micom_i2c(USER_MENU_REGISTER_ADDRESS[curr_menu_selection], value))
  {
    setPattern(PAT_ACK);  // plays once, then settles into READY
    show_success_msg();
    play_buzzer(TONE_TURN_ON);

    user_menu_confirmed_val[curr_menu_selection] = user_menu_curr_val[curr_menu_selection];
  }
  else
  {
    setFailurePattern();
    show_failure_msg();
    play_buzzer(TONE_ERROR);
    delay(1000);
  }

  oled_dirty = true;  // redraw the menu after the success/fail message
  update_active_timer();
}

void detect_joy_button_activity()
{
  uint8_t buttonRead = digitalRead(JOY_BUTTON_PIN);
  if (last_joy_button_read != buttonRead && buttonRead == LOW)
  {
    on_joy_button_pushed();
  }

  last_joy_button_read = buttonRead;
}

void detect_axis_activity()
{
  int x_digital = get_axis_digital_reading(X_AXIS_ID, analogRead(X_AXIS_PIN));
  x_digital *= -1; // HACKHACK, reverse direction

  // Y is NOT reversed (matches input_test after the OLED/Y-drift diagnosis)
  int y_digital = get_axis_digital_reading(Y_AXIS_ID, analogRead(Y_AXIS_PIN));

  // X axis -> change menu item (selection)
  if (x_digital != 0 && last_axis_digital[X_AXIS_ID] == 0)
  {
    int old_selection = curr_menu_selection;

    if (x_digital > 0)
    {
      curr_menu_selection = (curr_menu_selection + x_digital) % MENU_COUNT;
    }
    else
    {
      curr_menu_selection--;
      if (curr_menu_selection < 0)
        curr_menu_selection = MENU_COUNT-1;
    }

    // Changed selection: revert unsubmitted value so next time this menu is
    // shown it displays its confirmed value (the settings actually on the TV)
    user_menu_curr_val[old_selection] = user_menu_confirmed_val[old_selection];

    if (x_digital > 0)
      play_buzzer(TONE_TURN_ON);
    else
      play_buzzer(TONE_TURN_OFF);

    oled_dirty = true;
    update_active_timer();
  }

  // Y axis -> adjust current menu value
  if (y_digital != 0 && last_axis_digital[Y_AXIS_ID] == 0)
  {
    if (y_digital > 0)
    {
      user_menu_curr_val[curr_menu_selection] = min(user_menu_curr_val[curr_menu_selection] + USER_MENU_VALUE_INCR[curr_menu_selection], USER_MENU_MAX_VALUE[curr_menu_selection]);
    }
    else
    {
      user_menu_curr_val[curr_menu_selection] = max(user_menu_curr_val[curr_menu_selection] - USER_MENU_VALUE_INCR[curr_menu_selection], USER_MENU_MIN_VALUE[curr_menu_selection]);
    }

    if (y_digital > 0)
      play_buzzer(TONE_TURN_ON);
    else
      play_buzzer(TONE_TURN_OFF);

    oled_dirty = true;
    update_active_timer();
  }

  last_axis_digital[X_AXIS_ID] = x_digital;
  last_axis_digital[Y_AXIS_ID] = y_digital;

  update_axis();
}

// --- Trails (border animation) ---

static short boundaryStart = 0;
static short boundaryEnd = -48;
static void draw_trails()
{
#if USE_SSD1306
  if (boundaryStart >= TRIALCANVAS_BOUND_BOTTOM)
  {
    display.drawPixel(1, TRIALCANVAS_HEIGHT-1+1 - (boundaryStart - (TRIALCANVAS_BOUND_BOTTOM)), SSD1306_WHITE);
  }
  else if (boundaryStart >= TRIALCANVAS_BOUND_RIGHT)
  {
    display.drawPixel(TRIALCANVAS_WIDTH - 1+1 - (boundaryStart - (TRIALCANVAS_BOUND_RIGHT)), TRIALCANVAS_HEIGHT-1+1, SSD1306_WHITE);
  }
  else if (boundaryStart >= TRIALCANVAS_WIDTH)
  {
    display.drawPixel(TRIALCANVAS_WIDTH - 1+1, boundaryStart+1 - TRIALCANVAS_WIDTH, SSD1306_WHITE);
  }
  else
  {
    display.drawPixel(boundaryStart+1, 1, SSD1306_WHITE);
  }

  boundaryStart = (boundaryStart+1) % (TRIALCANVAS_BOUND);
  if (boundaryEnd >= 0)
  {
    if (boundaryEnd >= TRIALCANVAS_BOUND_BOTTOM)
    {
      display.drawPixel(1, TRIALCANVAS_HEIGHT-1+1 - (boundaryEnd - (TRIALCANVAS_BOUND_BOTTOM)), SSD1306_BLACK);
    }
    else if (boundaryEnd >= TRIALCANVAS_BOUND_RIGHT)
    {
      display.drawPixel(TRIALCANVAS_WIDTH - 1+1 - (boundaryEnd - (TRIALCANVAS_BOUND_RIGHT)), TRIALCANVAS_HEIGHT-1+1, SSD1306_BLACK);
    }
    else if (boundaryEnd >= TRIALCANVAS_WIDTH)
    {
      display.drawPixel(TRIALCANVAS_WIDTH - 1+1, boundaryEnd+1 - TRIALCANVAS_WIDTH, SSD1306_BLACK);
    }
    else
    {
      display.drawPixel(boundaryEnd+1, 1, SSD1306_BLACK);
    }

    boundaryEnd = (boundaryEnd+1) % (TRIALCANVAS_BOUND);
  }
  else
  {
    boundaryEnd += 1;
  }
#endif
}

// --- Setup ---
// NO I2C traffic here. NO EX BUS assertion here, not even briefly —
// driving EX BUS low during Arduino boot glitches the TV / blocks its boot.
// The OLED stays off until the first RGB mode entry.

void setup() {
  // Release EVERYTHING on the TV's 5-pin connector immediately at boot, so a
  // permanently-connected factory connector never blocks the TV from booting.
  // INPUT = high-Z = the correct non-interfering state: EX BUS floats to the
  // TV's normal-mode level; SDA/SCL stay released so the micom's tuner bus is
  // untouched. NOTE: driving these would be WORSE (LOW would hold the bus down).
  pinMode(EX_BUS_DRIVE, INPUT);        // EX BUS released (3.3V line), micom in control
  pinMode(SDA, INPUT);                 // A4 — release I2C, do not load TV bus
  pinMode(SCL, INPUT);                 // A5 — release I2C, do not load TV bus

  Serial.begin(9600);
  Serial.println(F("RGB I2C MOD serial initialized"));

  for(int i = 0; i < MENU_COUNT; ++i)
  {
    user_menu_curr_val[i] = USER_MENU_INIT_VALUE[i];
    user_menu_confirmed_val[i] = USER_MENU_INIT_VALUE[i];
  }

  // Safety: unused digital pins OUTPUT LOW to avoid driving voltage into TV
  // (skip D2 EX BUS, D7 joystick button, D10 toggle button, D12 buzzer;
  //  D11 ext LED is included — OUTPUT LOW is its correct initial state)
  for (int i = 3; i <= 13; i++) {
    if (i == JOY_BUTTON_PIN || i == RGB_TOGGLE_PIN || i == BUZZER_PIN) continue;
    pinMode(i, OUTPUT);
    digitalWrite(i, LOW);
  }

  pinMode(EXT_LED_PIN, OUTPUT);
  digitalWrite(EXT_LED_PIN, LOW);

  pinMode(A2, OUTPUT);
  digitalWrite(A2, LOW);
  pinMode(A3, OUTPUT);
  digitalWrite(A3, LOW);

  
  pinMode(JOY_BUTTON_PIN, INPUT);      // external pull-up + 100pF debounce
  pinMode(RGB_TOGGLE_PIN, INPUT);
  pinMode(X_AXIS_PIN, INPUT);
  pinMode(Y_AXIS_PIN, INPUT);

  // Measure the actual Y resting value now (joystick untouched at power-on)
  // and use it as the neutral, instead of the drifting hardcoded constant.
  calibrate_y_neutral();

  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);

  last_joy_button_read = HIGH;
  last_toggle_read = HIGH;
  tv_mode = MODE_COMPOSITE;
  oled_initialized = false;

  
  // Audible "alive" signal — buzzer only, no I2C
  play_buzzer(TONE_INIT);

  setPattern(PAT_IDLE);
  stepTimer = millis();

  Serial.println(F("Setup finished, waiting for RGB toggle button"));
  update_active_timer();
}

// True if the joystick is deflected on either axis, or its button is pressed.
// Used only to WAKE the screen saver — the RGB toggle button is intentionally
// excluded (it has its own handler and changes mode, not a wake action).
bool joystick_input_active()
{
  if (digitalRead(JOY_BUTTON_PIN) == LOW) return true;
  if (!is_axis_neutral(X_AXIS_ID, analogRead(X_AXIS_PIN))) return true;
  if (!is_axis_neutral(Y_AXIS_ID, analogRead(Y_AXIS_PIN))) return true;
  return false;
}

// Sync the edge-detection state to the current input, so a wake action is NOT
// re-registered as a menu move/submit by the normal handlers on the next loop.
void consume_current_input()
{
  last_joy_button_read = digitalRead(JOY_BUTTON_PIN);
  last_axis_digital[X_AXIS_ID] = get_axis_digital_reading(X_AXIS_ID, analogRead(X_AXIS_PIN));
  last_axis_digital[Y_AXIS_ID] = get_axis_digital_reading(Y_AXIS_ID, analogRead(Y_AXIS_PIN));
}

// --- Main loop ---

void loop() {

  // LED pattern engine runs in both modes — never blocks, no I2C involved
  updateLED();

  // RGB toggle button works in both modes
  detect_toggle_activity();

  // Everything below this point generates I2C traffic (display updates,
  // register writes) — only allowed while Arduino owns the bus (RGB mode)
  if (tv_mode != MODE_RGB)
  {
    return;
  }

  //>>>>>>>>>>>> SCREEN DIMMER AND SAVER
#if USE_SSD1306
  unsigned long inactiveTime = millis() - lastActiveTime;
#ifdef REDUCED_I2C_BUS
  // Send a dim command ONLY when the state changes (each dim() is an I2C
  // transaction). No screensaver invert churn.
  bool want_dim = (inactiveTime >= DIM_TIME);
  if (want_dim != oled_dimmed)
  {
    display.dim(want_dim);
    if (!want_dim) display.invertDisplay(false);
    oled_dimmed = want_dim;
  }

  // After a longer idle, turn the panel fully OFF (1-byte DISPLAYOFF command) —
  // saves power and prevents OLED burn-in. Woken in the INPUT section below.
  if (oled_initialized && !oled_off && inactiveTime >= OLED_OFF_TIME)
  {
    display.ssd1306_command(SSD1306_DISPLAYOFF);
    oled_off = true;
  }
#else
  if (inactiveTime >= DIM_TIME)
  {
    display.dim(true);
  }
  else
  {
    display.dim(false);
    display.invertDisplay(false);
  }

  if (inactiveTime >= SCREENSAVER_TIME)
  {
    display.invertDisplay( (inactiveTime / SCREENSAVER_TIME) % 2 == 1);
  }
#endif
#endif
  //<<<<<<<<< SCREEN DIMMER AND SAVER

  // >>>>>>>>>>>>>>>>>>>>>> INPUT
#if USE_SSD1306
  if (oled_off)
  {
    // Screen asleep: a joystick axis/button press WAKES it but is NOT
    // registered as a menu action. (oled_off is only ever set in REDUCED mode.)
    if (joystick_input_active())
    {
      display.ssd1306_command(SSD1306_DISPLAYON);
      display.dim(false);          // restore brightness immediately
      oled_off = false;
      oled_dimmed = false;
      oled_dirty = true;           // redraw the menu on wake
      consume_current_input();     // this wake press must not move/submit
      update_active_timer();       // reset idle timers (restart dim/off countdown)
    }
  }
  else
#else
  {
    detect_axis_activity();
    detect_joy_button_activity();
  }
#endif
  // <<<<<<<<<<<<<<<<<<<<< INPUT

  // >>>>>>>>>>>>>>>>>> DISPLAY
#if USE_SSD1306
  if (oled_initialized && !oled_off)
  {
#ifdef REDUCED_I2C_BUS
    // Push the framebuffer ONLY when something changed. No trails animation
    // (it would force a full-frame I2C write every loop iteration).
    if (oled_dirty)
    {
      clear_display_center();
      draw_user_menu();
      display.display();
      oled_dirty = false;
    }
#else
    clear_display_center();
    draw_user_menu();
    draw_trails();
    display.display();
#endif
  }
#endif
  // <<<<<<<<<<<<<<<<<< DISPLAY
}
