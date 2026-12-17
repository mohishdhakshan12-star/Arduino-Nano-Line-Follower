#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include <Arduino.h>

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

  // Initializes pins with STBY=LOW so motors never twitch at power-up
  void begin();

  void setDirectionConfig(bool invertLeft, bool invertRight, bool swapChannels = false);
  void setDirectionChangeDelay(uint16_t delayMs) { _dirChangeDelayMs = delayMs; }
  // Limit PWM change per setSpeeds() call to curb motor stall inrush & rail sag (0 = instant)
  void setMaxSlewStep(uint8_t stepPerUpdate) { _maxSlewStep = stepPerUpdate; }

  // Drive Left and Right motors independently (-255 .. +255)
  void setSpeeds(int16_t leftSpeed, int16_t rightSpeed);
  // Step speeds smoothly toward target using stepSize (non-blocking ramp helper)
  void stepToward(int16_t targetLeft, int16_t targetRight, uint8_t stepSize);

  void driveForward(uint8_t speed);
  void driveBackward(uint8_t speed);
  void driveLeftOnly(int16_t speed);
  void driveRightOnly(int16_t speed);
  void pivotRight(uint8_t speed);
  void pivotLeft(uint8_t speed);

  // Active short-brake both motors (fast stop, STBY stays HIGH)
  void shortBrake();

  // Stop both motors and drive STBY LOW
  void stopAndStandby();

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
  bool     _stbyActive;
  uint16_t _dirChangeDelayMs;
  uint8_t  _maxSlewStep;

  int16_t  _leftSpeed;
  int16_t  _rightSpeed;
  MotorDir _leftDir;
  MotorDir _rightDir;

  static int16_t slewStepValue(int16_t current, int16_t target, uint8_t maxStep);
};

#endif  // MOTOR_CONTROL_H
