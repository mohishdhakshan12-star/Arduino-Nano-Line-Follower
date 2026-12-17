/*
 * ============================================================================
 * STAGE 1: BASIC AUTOMATIC TB6612FNG MOTOR TEST (Arduino Nano - ATmega328P)
 * ============================================================================
 * Automatically runs all 7 required motor tests once after a 3-second safe
 * startup delay, then stops both motors safely with STBY = LOW.
 * Press the Arduino Nano RESET button to repeat the sequence.
 *
 * Confirmed Pin Connections (TB6612FNG):
 *   PWMA = D5 | AIN1 = D7 | AIN2 = D8   (Channel A -> Left Motor)
 *   PWMB = D6 | BIN1 = D9 | BIN2 = D10  (Channel B -> Right Motor)
 *   STBY = D4                            (HIGH = active, LOW = standby/off)
 * ============================================================================
 */

#include <Arduino.h>
#include "MotorTestConfig.h"
#include "MotorControl.h"

MotorControl motors(
    PIN_MOTOR_PWMA, PIN_MOTOR_AIN1, PIN_MOTOR_AIN2,
    PIN_MOTOR_PWMB, PIN_MOTOR_BIN1, PIN_MOTOR_BIN2,
    PIN_MOTOR_STBY);

// Adjust test speed (0..255) and step durations here
constexpr uint8_t  TEST_SPEED_PWM   = SAFE_START_PWM;  // Default: 80 (safe low speed)
constexpr uint16_t STARTUP_WAIT_MS  = 3000;            // Safe delay before motors move
constexpr uint16_t STEP_RUN_MS      = 2000;            // Duration of each test movement
constexpr uint16_t STEP_PAUSE_MS    = 1000;            // Stop + STBY=LOW pause between steps

static void pauseBetweenSteps() {
  motors.stopAndStandby();  // STBY = LOW
  delay(STEP_PAUSE_MS);
}

void setup() {
  // 1. Initialize motor driver FIRST so STBY is immediately LOW on startup
  motors.begin();
  motors.setDirectionConfig(DEFAULT_LEFT_MOTOR_INVERTED,
                            DEFAULT_RIGHT_MOTOR_INVERTED,
                            DEFAULT_SWAP_MOTOR_CHANNELS);
  motors.setDirectionChangeDelay(DIRECTION_CHANGE_DELAY_MS);

  Serial.begin(SERIAL_BAUD_RATE);
  Serial.println(F("\n=== STAGE 1: BASIC MOTOR TEST ==="));
  Serial.print(F("Speed PWM: "));
  Serial.println(TEST_SPEED_PWM);
  Serial.println(F("Motors OFF (STBY=LOW). Starting in 3 seconds..."));

  // Safe startup wait so motors never move unexpectedly on power-up
  delay(STARTUP_WAIT_MS);

  // Test 1: Both motors forward
  Serial.println(F("1. Both motors FORWARD"));
  motors.driveForward(TEST_SPEED_PWM);
  delay(STEP_RUN_MS);
  pauseBetweenSteps();

  // Test 2: Left motor only
  Serial.println(F("2. LEFT motor ONLY"));
  motors.driveLeftOnly(TEST_SPEED_PWM);
  delay(STEP_RUN_MS);
  pauseBetweenSteps();

  // Test 3: Right motor only
  Serial.println(F("3. RIGHT motor ONLY"));
  motors.driveRightOnly(TEST_SPEED_PWM);
  delay(STEP_RUN_MS);
  pauseBetweenSteps();

  // Test 4: Both motors backward
  Serial.println(F("4. Both motors BACKWARD"));
  motors.driveBackward(TEST_SPEED_PWM);
  delay(STEP_RUN_MS);
  pauseBetweenSteps();

  // Test 5: Left forward, Right backward
  Serial.println(F("5. LEFT forward, RIGHT backward"));
  motors.pivotRight(TEST_SPEED_PWM);
  delay(STEP_RUN_MS);
  pauseBetweenSteps();

  // Test 6: Left backward, Right forward
  Serial.println(F("6. LEFT backward, RIGHT forward"));
  motors.pivotLeft(TEST_SPEED_PWM);
  delay(STEP_RUN_MS);
  pauseBetweenSteps();

  // Test 7: Stop both motors (STBY = LOW)
  Serial.println(F("7. STOP both motors (STBY = LOW)"));
  motors.stopAndStandby();
  Serial.println(F("=== TEST COMPLETE (Press RESET to run again) ==="));
}

void loop() {
  // Keep motors stopped safely after completing the 7-step test sequence
}
