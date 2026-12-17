#ifndef CONFIGURATION_H
#define CONFIGURATION_H

#include <Arduino.h>

// ============================================================================
// ARDUINO NANO (ATmega328P) HARDWARE PIN CONFIGURATION
// ============================================================================
// TB6612FNG Dual Motor Driver
constexpr uint8_t PIN_MOTOR_PWMA = 5;   // D5 (PWM)
constexpr uint8_t PIN_MOTOR_AIN1 = 7;   // D7
constexpr uint8_t PIN_MOTOR_AIN2 = 8;   // D8

constexpr uint8_t PIN_MOTOR_PWMB = 6;   // D6 (PWM)
constexpr uint8_t PIN_MOTOR_BIN1 = 9;   // D9
constexpr uint8_t PIN_MOTOR_BIN2 = 10;  // D10

constexpr uint8_t PIN_MOTOR_STBY = 4;   // D4 (HIGH = active, LOW = standby)

// I2C Display (GM009605v4.3 / 128x64 SSD1306 OLED on SDA = A4, SCL = A5)
constexpr uint8_t  OLED_I2C_ADDRESS = 0x3C;     // Confirmed 0x3C SSD1306 (with 0x3D fallback)
constexpr uint32_t OLED_I2C_CLOCK   = 100000L;  // Proven 100 kHz I2C clock
constexpr uint8_t  OLED_CONTRAST    = 180;      // Balanced brightness & lower OLED rail ripple
#define OLED_USE_SH1106 0

// Menu Push Buttons (INPUT_PULLUP -> Pressed = LOW)
constexpr uint8_t PIN_BTN_NONE  = 255;
constexpr uint8_t PIN_BTN_UP    = PIN_BTN_NONE;  // Optional 4th button (disabled; D2 used for IR8)
constexpr uint8_t PIN_BTN_DOWN  = 3;             // D3  - Next item / Decrease value
constexpr uint8_t PIN_BTN_ENTER = 11;            // D11 - Select / Increase value
constexpr uint8_t PIN_BTN_BACK  = 12;            // D12 - Back / Save & Exit / Emergency Stop

// Button debouncer tuning (integrator + majority vote). Lower values = more sensitive/faster,
// higher values = more noise immunity.
constexpr uint8_t  BTN_SAMPLE_MS        = 2;    // Integrator step period
constexpr uint8_t  BTN_INTEGRATOR_MAX   = 10;   // Net LOW samples needed to press (10 x 2 ms = ~20 ms)
constexpr uint8_t  BTN_VOTE_SAMPLES     = 5;    // Quick reads per sample (25 us apart)
constexpr uint8_t  BTN_VOTE_LOW_MIN     = 4;    // Reads that must be LOW (of BTN_VOTE_SAMPLES)
constexpr uint16_t BTN_LOCKOUT_MS       = 220;  // Minimum gap between triggers (prevents double-fire)
constexpr uint16_t BTN_REPEAT_DELAY_MS  = 550;  // Hold time before value auto-repeat begins
constexpr uint16_t BTN_REPEAT_PERIOD_MS = 140;  // Auto-repeat period while held in editor

// Eight IR Line Sensors (Leftmost IR1 -> Rightmost IR8)
constexpr uint8_t NUM_IR_SENSORS = 8;
constexpr uint8_t IR_SENSOR_PINS[NUM_IR_SENSORS] = {
    A0,   // IR1 (Leftmost)
    A1,   // IR2
    A2,   // IR3
    A3,   // IR4
    A6,   // IR5 (Analog-only pin -> ADC thresholded)
    A7,   // IR6 (Analog-only pin -> ADC thresholded)
    13,   // IR7 (D13 - Digital-only)
    2     // IR8 (D2  - Digital-only)
};

// Configurable sensor position weights from Leftmost (IR1) to Rightmost (IR8)
constexpr int16_t IR_SENSOR_WEIGHTS[NUM_IR_SENSORS] = {
    -35, -25, -15, -5, 5, 15, 25, 35
};

// ============================================================================
// DEFAULT TUNING & MOTOR CONFIGURATION
// ============================================================================
constexpr float    DEFAULT_KP                = 2.2f;
constexpr float    DEFAULT_KI                = 0.0f;
constexpr float    DEFAULT_KD                = 14.0f;  // Tuned for base speed 120

constexpr uint8_t  DEFAULT_BASE_SPEED        = 120;   // Cruising PWM (0..255)
constexpr uint8_t  DEFAULT_MAX_SPEED         = 230;   // Maximum PWM clamp (0..255) - must be >= STRAIGHT_BOOST_SPEED
constexpr int16_t  DEFAULT_MIN_SPEED         = -70;   // Inner wheel reverse limit while following (sharp corners use TURN_* below)

// Straight-line boost: cruise at the menu Speed (item 4) and only accelerate toward
// STRAIGHT_BOOST_SPEED after the line has stayed centered for a while. Any drift, corner or line
// loss drops straight back to the cruise speed, so corners are never entered at full speed.
constexpr uint8_t  STRAIGHT_BOOST_SPEED      = 200;   // Top speed on confirmed straights
constexpr uint16_t STRAIGHT_BOOST_AFTER_MS   = 400;   // Centered time required before boosting
constexpr float    STRAIGHT_CENTER_POS       = 6.0f;  // |pos| <= 6 counts as "centered"
constexpr float    STRAIGHT_BREAK_POS        = 10.0f; // |pos| > 10 cancels the boost immediately
constexpr uint8_t  STRAIGHT_BOOST_STEP       = 3;     // PWM added per 8 ms tick while boosting (~375 PWM/s)

// 90-degree corner handler (brake -> controlled arc turn -> re-lock)
//   Triggered when 3 outer sensors on ONE side see the line and the opposite outer pair does not.
// Overshoot recovery: when the line vanishes the bot ALWAYS turns toward the side the line was
// last on (>= LAST_SIDE_MIN_POS off-center). It never reverses direction, so it cannot run the
// track backwards; if the line is not found within RECOVER_MAX_MS it stops.
constexpr float    LAST_SIDE_MIN_POS         = 6.0f;  // Error needed before a side is remembered
constexpr uint8_t  RECOVER_OUTER_PWM         = 100;   // Outer wheel while searching for the line
constexpr int16_t  RECOVER_INNER_PWM         = -45;   // Inner wheel (negative = reverse)
constexpr uint16_t RECOVER_MAX_MS            = 1200;  // Stop if the line is not re-found in this time

// Whole bar sees one colour (surface change black-on-white <-> white-on-black)
constexpr uint16_t ALL_ACTIVE_TIMEOUT_MS     = 1200;  // Keep crawling straight this long before giving up
constexpr uint8_t  ALL_ACTIVE_SPEED          = 90;    // Crawl speed while the whole bar sees one colour

// Line colour: 0 = auto-detect (black-on-white or white-on-black), 1 = force black line, 2 = force white line
#define LINE_COLOR_MODE 0
constexpr float    TURN_EXIT_POS             = 9.0f;  // Turn ends when line is within +-9 of center
constexpr uint8_t  TURN_EXIT_SPEED           = 90;   // Speed cap right after a turn...
constexpr uint16_t TURN_EXIT_RAMP_MS         = 150;   // ...for this long, so it does not rocket out of the corner
constexpr uint8_t  CORNER_BRAKE_BASE         = 70;    // Short-brake length (ms) = (baseSpeed - 70) / 5, max 30 ms

// Motor direction mapping (Left motor inverted per hardware motor test)
constexpr bool     DEFAULT_LEFT_INVERTED     = true;
constexpr bool     DEFAULT_RIGHT_INVERTED    = false;
constexpr bool     DEFAULT_SWAP_CHANNELS     = false;

// Sensor polarity: HIGH = dark/black surface; auto-detects Black-on-White & White-on-Black
constexpr bool     DEFAULT_ACTIVE_HIGH_DARK  = true;
constexpr bool     DEFAULT_TRACK_BLACK_LINE  = true;
constexpr bool     DEFAULT_USE_ANALOG_IR     = true;
constexpr uint16_t DEFAULT_IR_THRESHOLD      = 512;
constexpr uint16_t MIN_CALIBRATION_SPAN      = 100;

constexpr uint16_t DEFAULT_LINE_LOSS_MS      = 2500;  // Pivot up to 2.5 s to catch overshoot before stopping
constexpr uint8_t  MOTOR_TEST_PWM            = 90;    // Safe speed during 4-step Motor Test
constexpr uint16_t MOTOR_TEST_STEP_MS        = 2000;  // 2 seconds per Motor Test step
constexpr uint16_t MOTOR_TEST_PAUSE_MS       = 250;   // Safe STBY=LOW pause between reversals
constexpr uint8_t  CAL_ROTATE_PWM            = 90;    // Speed for full-left rotation calibration
constexpr uint16_t CALIBRATION_DURATION_MS   = 4500;  // Full-left spin calibration duration
constexpr uint16_t PID_LOOP_INTERVAL_MS      = 8;     // 125 Hz zero-lag control loop

// Power-rail protection & motor soft-start slew limiting
constexpr uint8_t  MOTOR_SLEW_STEP_RUN       = 0;     // Zero slew lag during PID steering
constexpr uint8_t  MOTOR_SLEW_STEP_TEST      = 12;    // Max PWM delta per 10 ms ramp tick
constexpr uint16_t PWR_LOW_STOP_MV           = 3850;  // Emergency stop if sustained 5V rail < 3.85V
constexpr uint16_t PWR_WARN_LOW_MV           = 4450;  // Menu low-rail warning threshold
constexpr uint16_t PWR_WARN_HIGH_MV          = 5550;  // Menu over-voltage warning threshold

constexpr uint32_t SERIAL_BAUD_RATE          = 115200;
// Persistent settings stored in EEPROM (Kp, Kd, Base Speed only; calibration stays in RAM!)
struct RobotConfig {
  uint16_t magic;
  uint8_t  version;

  float    kp;
  float    ki;
  float    kd;

  uint8_t  baseSpeed;
  uint8_t  maxSpeed;
  int16_t  minSpeed;

  bool     invertLeft;
  bool     invertRight;
  bool     swapChannels;

  bool     activeHighOnDark;
  bool     useAnalogRead;
  uint16_t lineLossTimeoutMs;

  uint8_t  checksum;
};

constexpr uint16_t EEPROM_CONFIG_MAGIC   = 0x4C46;  // 'LF'
constexpr uint8_t  EEPROM_CONFIG_VERSION = 16;  // Bumped so the new 200-speed defaults replace old saved values

#endif  // CONFIGURATION_H
