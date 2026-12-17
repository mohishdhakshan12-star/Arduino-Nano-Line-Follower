#ifndef MOTOR_TEST_CONFIG_H
#define MOTOR_TEST_CONFIG_H

#include <Arduino.h>

// ============================================================================
// STAGE 1: TB6612FNG MOTOR DRIVER PIN CONFIGURATION (Arduino Nano ATmega328P)
// ============================================================================
// Confirmed hardware pin mapping:
//   Channel A -> Left Motor  (default)
//   Channel B -> Right Motor (default)
//   STBY      -> Standby control (HIGH = enabled, LOW = standby/off)

constexpr uint8_t PIN_MOTOR_PWMA = 5;   // D5 (Timer0 PWM)
constexpr uint8_t PIN_MOTOR_AIN1 = 7;   // D7
constexpr uint8_t PIN_MOTOR_AIN2 = 8;   // D8

constexpr uint8_t PIN_MOTOR_PWMB = 6;   // D6 (Timer0 PWM)
constexpr uint8_t PIN_MOTOR_BIN1 = 9;   // D9
constexpr uint8_t PIN_MOTOR_BIN2 = 10;  // D10

constexpr uint8_t PIN_MOTOR_STBY = 4;   // D4

// ============================================================================
// CONFIGURABLE MOTOR DIRECTION MAPPING
// ============================================================================
// Update these defaults after Stage 1 hardware verification so that positive
// speeds move both wheels FORWARD and Left/Right channels match the chassis.
constexpr bool DEFAULT_LEFT_MOTOR_INVERTED  = true;   // Verified: Left motor inverted
constexpr bool DEFAULT_RIGHT_MOTOR_INVERTED = false;
constexpr bool DEFAULT_SWAP_MOTOR_CHANNELS  = false;  // true swaps A <-> B

// ============================================================================
// SPEED & SAFETY PARAMETERS
// ============================================================================
constexpr uint8_t  SAFE_START_PWM            = 80;    // Safe low starting speed (0..255)
constexpr uint8_t  PWM_STEP_SIZE             = 15;    // +/- adjustment increment
constexpr uint8_t  PWM_MIN_LIMIT             = 0;
constexpr uint8_t  PWM_MAX_LIMIT             = 255;

// Dead-time pause before reversing a motor's direction (protects H-bridge & PSU)
constexpr uint16_t DIRECTION_CHANGE_DELAY_MS = 200;

// Automatic safety timeout: puts TB6612FNG into STBY=LOW if motor runs too long
constexpr uint32_t DEFAULT_SAFETY_TIMEOUT_MS = 5000;
constexpr uint32_t MIN_SAFETY_TIMEOUT_MS     = 500;
constexpr uint32_t MAX_SAFETY_TIMEOUT_MS     = 30000;

// Automated 7-step test sequence timings
constexpr uint32_t AUTO_TEST_STEP_RUN_MS     = 2000;
constexpr uint32_t AUTO_TEST_STEP_PAUSE_MS   = 1000;

// Serial Monitor baud rate
constexpr uint32_t SERIAL_BAUD_RATE          = 115200;

#endif  // MOTOR_TEST_CONFIG_H
