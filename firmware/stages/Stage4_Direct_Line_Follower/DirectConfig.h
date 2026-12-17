#ifndef DIRECT_CONFIG_H
#define DIRECT_CONFIG_H

#include <Arduino.h>

// ============================================================================
// STAGE 4 (DIRECT MODE): DPDT SWITCH + NANO + TB6612FNG + 8 IR (NO BUTTON/OLED)
// ============================================================================
// TB6612FNG Dual Motor Driver (Verified Stage 1)
constexpr uint8_t PIN_MOTOR_PWMA = 5;   // D5 (PWM)
constexpr uint8_t PIN_MOTOR_AIN1 = 7;   // D7
constexpr uint8_t PIN_MOTOR_AIN2 = 8;   // D8

constexpr uint8_t PIN_MOTOR_PWMB = 6;   // D6 (PWM)
constexpr uint8_t PIN_MOTOR_BIN1 = 9;   // D9
constexpr uint8_t PIN_MOTOR_BIN2 = 10;  // D10

constexpr uint8_t PIN_MOTOR_STBY = 4;   // D4 (HIGH = active, LOW = standby)

// Motor direction mapping (Verified: Left motor inverted)
constexpr bool LEFT_MOTOR_INVERTED  = true;
constexpr bool RIGHT_MOTOR_INVERTED = false;
constexpr bool SWAP_MOTOR_CHANNELS  = false;

// Eight IR Sensors: Leftmost IR1 -> Rightmost IR8 (Verified Stage 2)
constexpr uint8_t NUM_IR_SENSORS = 8;
constexpr uint8_t IR_SENSOR_PINS[NUM_IR_SENSORS] = {
    A0,   // IR1 (Leftmost)
    A1,   // IR2
    A2,   // IR3
    A3,   // IR4
    A6,   // IR5 (Analog-only pin -> ADC thresholded)
    A7,   // IR6 (Analog-only pin -> ADC thresholded)
    13,   // IR7 (D13 - Digital-only; keep strictly INPUT!)
    2     // IR8 (D2  - Digital-only)
};

// Configurable sensor position weights from Leftmost (IR1) to Rightmost (IR8)
constexpr int16_t IR_SENSOR_WEIGHTS[NUM_IR_SENSORS] = {
    -35, -25, -15, -5, 5, 15, 25, 35
};

// Sensor configuration (Verified Stage 2)
constexpr bool     IR_USE_ANALOG_READ     = true;   // ADC on A0-A3, A6, A7; digital on D13, D2
constexpr bool     IR_ACTIVE_HIGH_ON_DARK = true;   // HIGH = BLACK surface
constexpr bool     IR_TRACK_BLACK_LINE    = true;   // true = Black line, false = White line
constexpr uint16_t IR_ANALOG_THRESHOLD    = 512;    // Midpoint between ~42-299 (WHT) & ~751-930 (BLK)

// ============================================================================
// PID & SPEED TUNING PARAMETERS
// ============================================================================
constexpr float    PID_KP                 = 3.0f;
constexpr float    PID_KI                 = 0.0f;
constexpr float    PID_KD                 = 15.0f;

constexpr uint8_t  BASE_SPEED_PWM         = 105;    // Safe starting cruising speed (0..255)
constexpr uint8_t  MAX_SPEED_PWM          = 175;    // Maximum motor speed limit (0..255)
constexpr int16_t  MIN_SPEED_PWM          = 0;      // Minimum motor speed (-200..255; <0 reverses inner wheel)

// Startup & safety timings
constexpr uint16_t STARTUP_DELAY_MS       = 2000;   // Motors stay STBY=LOW for 2s after DPDT ON
constexpr uint16_t PID_LOOP_INTERVAL_MS   = 8;      // ~125 Hz PID update rate
constexpr uint16_t LINE_LOSS_TIMEOUT_MS   = 800;    // Stop safely if line lost > 800 ms

constexpr uint32_t SERIAL_BAUD_RATE       = 115200;
constexpr uint16_t SERIAL_DEBUG_MS        = 250;

#endif  // DIRECT_CONFIG_H
