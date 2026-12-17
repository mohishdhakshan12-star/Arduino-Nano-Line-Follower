/*
 * ============================================================================
 * STAGE 4 (DIRECT MODE): DPDT SWITCH + NANO + TB6612FNG + 8 IR LINE FOLLOWER
 * ============================================================================
 * Designed for direct bench/track testing WITHOUT push buttons or OLED display.
 *
 * Operation:
 *   1. Flip DPDT power switch ON.
 *   2. Motors remain safely locked OFF (STBY = LOW) for 2 seconds (STARTUP_DELAY_MS).
 *   3. Robot reads all 8 IR sensors (~125 Hz) and follows the line with PID.
 *   4. On line loss, robot steers toward the last seen side up to 800 ms, then
 *      stops safely (STBY = LOW) until the DPDT switch is cycled OFF -> ON.
 * ============================================================================
 */

#include <Arduino.h>
#include "DirectConfig.h"
#include "MotorControl.h"
#include "IRSensor.h"
#include "PIDController.h"

static MotorControl motors(
    PIN_MOTOR_PWMA, PIN_MOTOR_AIN1, PIN_MOTOR_AIN2,
    PIN_MOTOR_PWMB, PIN_MOTOR_BIN1, PIN_MOTOR_BIN2,
    PIN_MOTOR_STBY);

static IRSensor irSensors(IR_SENSOR_PINS, IR_SENSOR_WEIGHTS, NUM_IR_SENSORS);
static PIDController pid(PID_KP, PID_KI, PID_KD);

static float    lastError       = 0.0f;
static bool     lineLostActive  = false;
static bool     safetyStopped   = false;
static uint32_t lineLostStartMs = 0;
static uint32_t lastPidMs       = 0;
static uint32_t lastSerialMs    = 0;

void setup() {
  // 1. Lock TB6612FNG motors OFF immediately so they never twitch on DPDT ON
  motors.begin();
  motors.setDirectionConfig(LEFT_MOTOR_INVERTED, RIGHT_MOTOR_INVERTED, SWAP_MOTOR_CHANNELS);

  irSensors.begin(IR_USE_ANALOG_READ,
                  IR_ACTIVE_HIGH_ON_DARK,
                  IR_TRACK_BLACK_LINE,
                  IR_ANALOG_THRESHOLD);

  Serial.begin(SERIAL_BAUD_RATE);
  Serial.println(F("\n=== STAGE 4: DIRECT DPDT LINE FOLLOWER ==="));
  Serial.println(F("Motors OFF (STBY=LOW). Starting in 2 seconds..."));

  // Safe startup wait after flipping DPDT switch ON
  delay(STARTUP_DELAY_MS);

  pid.reset();
  lastPidMs = millis();
  Serial.println(F("PID Line Following ACTIVE."));
}

void loop() {
  if (safetyStopped) {
    return;
  }

  const uint32_t now = millis();
  if (now - lastPidMs < PID_LOOP_INTERVAL_MS) {
    return;
  }
  const uint16_t dtMs = static_cast<uint16_t>(now - lastPidMs);
  lastPidMs = now;

  irSensors.readAll();

  float pos = 0.0f;
  const bool lineFound = irSensors.calculateLinePosition(pos);

  int16_t leftSpd  = 0;
  int16_t rightSpd = 0;

  if (lineFound) {
    lineLostActive = false;
    lastError      = pos;

    const float correction = pid.compute(pos, dtMs);
    leftSpd  = constrain(static_cast<int16_t>(BASE_SPEED_PWM + correction),
                         MIN_SPEED_PWM, static_cast<int16_t>(MAX_SPEED_PWM));
    rightSpd = constrain(static_cast<int16_t>(BASE_SPEED_PWM - correction),
                         MIN_SPEED_PWM, static_cast<int16_t>(MAX_SPEED_PWM));
    motors.setSpeeds(leftSpd, rightSpd);
  } else {
    if (!lineLostActive) {
      lineLostActive  = true;
      lineLostStartMs = now;
    }

    if (now - lineLostStartMs >= LINE_LOSS_TIMEOUT_MS) {
      motors.stopAndStandby();
      safetyStopped = true;
      Serial.println(F("[STOP] Line lost timeout -> STBY LOW (cycle DPDT switch to restart)"));
      return;
    }

    // Recovery: turn sharply toward the side where the line was last detected
    if (lastError < -5.0f) {
      leftSpd  = MIN_SPEED_PWM;
      rightSpd = static_cast<int16_t>(BASE_SPEED_PWM);
    } else if (lastError > 5.0f) {
      leftSpd  = static_cast<int16_t>(BASE_SPEED_PWM);
      rightSpd = MIN_SPEED_PWM;
    } else {
      leftSpd  = static_cast<int16_t>(BASE_SPEED_PWM);
      rightSpd = static_cast<int16_t>(BASE_SPEED_PWM);
    }
    motors.setSpeeds(leftSpd, rightSpd);
  }

  if (now - lastSerialMs >= SERIAL_DEBUG_MS) {
    lastSerialMs = now;
    Serial.print(F("IR:["));
    for (uint8_t i = 0; i < NUM_IR_SENSORS; i++) {
      Serial.print(irSensors.isLineDetected(i) ? '1' : '0');
    }
    Serial.print(F("] err="));
    Serial.print(lastError, 1);
    Serial.print(F(" L="));
    Serial.print(leftSpd);
    Serial.print(F(" R="));
    Serial.println(rightSpd);
  }
}
