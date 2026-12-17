#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include <Arduino.h>

// Logical direction for an individual motor channel
enum class MotorDir : int8_t {
  REVERSE = -1,
  STOP    =  0,
  FORWARD =  1
};

class MotorControl {
 public:
  MotorControl(uint8_t pwmA, uint8_t aIn1, uint8_t aIn2,
               uint8_t pwmB, uint8_t bIn1, uint8_t bIn2,
               uint8_t stbyPin);

  // Initializes all pins safely with STBY held LOW so motors never twitch on boot.
  void begin();

  // Configurable motor direction and channel mapping
  void setDirectionConfig(bool invertLeft, bool invertRight, bool swapChannels = false);
  bool isLeftInverted() const { return _invertLeft; }
  bool isRightInverted() const { return _invertRight; }
  bool areChannelsSwapped() const { return _swapChannels; }

  // Dead-time delay (ms) applied when reversing motor direction
  void setDirectionChangeDelay(uint16_t delayMs) { _dirChangeDelayMs = delayMs; }

  // Drive left and right motors independently with signed speed (-255..+255).
  // Automatically enables STBY (HIGH) when either speed is non-zero, and
  // inserts a short stop dead-time if either motor is reversing direction.
  void setSpeeds(int16_t leftSpeed, int16_t rightSpeed);

  // Convenience helpers for standard maneuvers (speed: 0..255)
  void driveForward(uint8_t speed);
  void driveBackward(uint8_t speed);
  void driveLeftOnly(int16_t speed);
  void driveRightOnly(int16_t speed);
  void pivotRight(uint8_t speed);  // Left forward, Right backward
  void pivotLeft(uint8_t speed);   // Left backward, Right forward

  // Stop both motors (PWM=0, IN1/IN2=LOW) and set STBY LOW (low-power safe off)
  void stopAndStandby();

  // Active short-brake (IN1=HIGH, IN2=HIGH, PWM=0) briefly, then enter standby
  void brakeAndStandby(uint16_t brakeHoldMs = 100);

  // Query current state
  bool isStandbyEnabled() const { return !_stbyActive; }  // true when STBY == LOW
  bool isRunning() const { return _stbyActive && (_leftSpeed != 0 || _rightSpeed != 0); }
  int16_t getLeftSpeed() const { return _leftSpeed; }
  int16_t getRightSpeed() const { return _rightSpeed; }

 private:
  void applyChannelRaw(uint8_t pwmPin, uint8_t in1Pin, uint8_t in2Pin,
                       int16_t signedSpeed, bool invert);
  static MotorDir directionOf(int16_t speed);

  const uint8_t _pwmA;
  const uint8_t _aIn1;
  const uint8_t _aIn2;
  const uint8_t _pwmB;
  const uint8_t _bIn1;
  const uint8_t _bIn2;
  const uint8_t _stbyPin;

  bool     _invertLeft;
  bool     _invertRight;
  bool     _swapChannels;
  bool     _stbyActive;  // true when STBY pin is driven HIGH
  uint16_t _dirChangeDelayMs;

  int16_t  _leftSpeed;
  int16_t  _rightSpeed;
  MotorDir _leftDir;
  MotorDir _rightDir;
};

#endif  // MOTOR_CONTROL_H
