#ifndef SENSOR_TEST_CONFIG_H
#define SENSOR_TEST_CONFIG_H

#include <Arduino.h>

// ============================================================================
// STAGE 2: EIGHT IR SENSOR + I2C OLED (0x3C) CONFIGURATION (Arduino Nano)
// ============================================================================
// Confirmed hardware pin budget (D0 & D1 free for USB Serial!):
//   TB6612FNG : D4(STBY), D5(PWMA), D6(PWMB), D7(AIN1), D8(AIN2), D9(BIN1), D10(BIN2)
//   I2C OLED  : A4(SDA), A5(SCL)  [Confirmed 0x3C, SSD1306 128x64]
//   Buttons   : D3(DOWN), D11(ENTER), D12(BACK)  [Not used in Stage 2]
//   8 IR Pins : A0, A1, A2, A3, A6, A7, D13, D2  [Leftmost IR1 -> Rightmost IR8]

constexpr uint8_t NUM_IR_SENSORS = 8;

constexpr uint8_t IR_SENSOR_PINS[NUM_IR_SENSORS] = {
    A0,   // IR1 (Leftmost)
    A1,   // IR2
    A2,   // IR3
    A3,   // IR4
    A6,   // IR5 (Analog-only pin -> ADC thresholded)
    A7,   // IR6 (Analog-only pin -> ADC thresholded)
    13,   // IR7 (D13 - Digital-only pin)
    2     // IR8 (D2  - Digital-only pin)
};

// Motor STBY pin driven LOW during Stage 2 so motors remain safely disabled
constexpr uint8_t PIN_MOTOR_STBY_SAFE = 4;

// ============================================================================
// I2C OLED DISPLAY CONFIGURATION (SDA = A4, SCL = A5)
// ============================================================================
constexpr uint8_t  OLED_I2C_ADDRESS = 0x3C;     // Confirmed 0x3C SSD1306
constexpr uint32_t OLED_I2C_CLOCK   = 100000L;  // Proven 100 kHz I2C clock
#define OLED_USE_SH1106 0

// ============================================================================
// ADJUSTABLE SENSOR MODE & POLARITY SETTINGS
// ============================================================================
// ANALOG reads A0-A3, A6, A7 via analogRead() (works for both analog & digital
// sensors and lets us inspect exact levels), while D13 & D2 use digitalRead().
constexpr bool DEFAULT_USE_ANALOG_READ     = true;

// Sensor electrical polarity (change to false if 0s and 1s appear inverted):
//   true  = Sensor outputs HIGH (or higher ADC) over BLACK/DARK surface
//   false = Sensor outputs LOW  (or lower ADC)  over BLACK/DARK surface
constexpr bool DEFAULT_ACTIVE_HIGH_ON_DARK = true;

// Target line color:
//   true  = BLACK line on WHITE surface
//   false = WHITE line on BLACK surface
constexpr bool DEFAULT_TRACK_BLACK_LINE    = true;

constexpr uint16_t DEFAULT_ANALOG_THRESHOLD = 512;
constexpr uint16_t MIN_CALIBRATION_SPAN     = 100;

constexpr uint32_t SERIAL_BAUD_RATE         = 115200;
constexpr uint16_t OLED_REFRESH_INTERVAL_MS = 60;
constexpr uint16_t OLED_ADC_REFRESH_MS      = 250;
constexpr uint16_t SERIAL_REPORT_MS         = 500;
constexpr uint16_t CALIBRATION_DURATION_MS  = 5000;

#endif  // SENSOR_TEST_CONFIG_H
