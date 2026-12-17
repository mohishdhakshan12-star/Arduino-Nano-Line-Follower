#include "MotorControl.h"

MotorControl::MotorControl(uint8_t pwmA, uint8_t aIn1, uint8_t aIn2,
                           uint8_t pwmB, uint8_t bIn1, uint8_t bIn2,
                           uint8_t stbyPin)
    : _pwmA(pwmA),
      _aIn1(aIn1),
      _aIn2(aIn2),
      _pwmB(pwmB),
      _bIn1(bIn1),
      _bIn2(bIn2),
      _stbyPin(stbyPin),
      _invertLeft(false),
      _invertRight(false),
      _swapChannels(false),
      _stbyActive(false),
      _dirChangeDelayMs(200),
      _leftSpeed(0),
      _rightSpeed(0),
      _leftDir(MotorDir::STOP),
      _rightDir(MotorDir::STOP) {}

void MotorControl::begin() {
  // Drive STBY LOW first before configuring as OUTPUT so TB6612FNG outputs
  // remain in high-impedance standby and motors cannot glitch at startup.
  digitalWrite(_stbyPin, LOW);
  pinMode(_stbyPin, OUTPUT);

  // Pre-load LOW on all direction and PWM pins before switching to OUTPUT.
  digitalWrite(_aIn1, LOW);
  digitalWrite(_aIn2, LOW);
  digitalWrite(_pwmA, LOW);
  digitalWrite(_bIn1, LOW);
  digitalWrite(_bIn2, LOW);
  digitalWrite(_pwmB, LOW);

  pinMode(_aIn1, OUTPUT);
  pinMode(_aIn2, OUTPUT);
  pinMode(_pwmA, OUTPUT);
  pinMode(_bIn1, OUTPUT);
  pinMode(_bIn2, OUTPUT);
  pinMode(_pwmB, OUTPUT);

  analogWrite(_pwmA, 0);
  analogWrite(_pwmB, 0);

  _stbyActive = false;
  _leftSpeed  = 0;
  _rightSpeed = 0;
  _leftDir    = MotorDir::STOP;
  _rightDir   = MotorDir::STOP;
}

void MotorControl::setDirectionConfig(bool invertLeft, bool invertRight, bool swapChannels) {
  // Stop safely before changing direction mapping so motors never slam reverse
  if (isRunning()) {
    stopAndStandby();
  }
  _invertLeft   = invertLeft;
  _invertRight  = invertRight;
  _swapChannels = swapChannels;
}

MotorDir MotorControl::directionOf(int16_t speed) {
  if (speed > 0) return MotorDir::FORWARD;
  if (speed < 0) return MotorDir::REVERSE;
  return MotorDir::STOP;
}

void MotorControl::setSpeeds(int16_t leftSpeed, int16_t rightSpeed) {
  leftSpeed  = constrain(leftSpeed, -255, 255);
  rightSpeed = constrain(rightSpeed, -255, 255);

  // If both speeds are zero, power down safely with STBY LOW
  if (leftSpeed == 0 && rightSpeed == 0) {
    stopAndStandby();
    return;
  }

  const MotorDir newLeftDir  = directionOf(leftSpeed);
  const MotorDir newRightDir = directionOf(rightSpeed);

  // Detect any direct polarity reversal (FORWARD <-> REVERSE) on either motor
  const bool leftReversing =
      (_leftDir != MotorDir::STOP && newLeftDir != MotorDir::STOP && _leftDir != newLeftDir);
  const bool rightReversing =
      (_rightDir != MotorDir::STOP && newRightDir != MotorDir::STOP && _rightDir != newRightDir);

  if ((leftReversing || rightReversing) && _dirChangeDelayMs > 0) {
    // Coast to zero and wait dead-time before applying reversed polarity
    analogWrite(_pwmA, 0);
    analogWrite(_pwmB, 0);
    digitalWrite(_aIn1, LOW);
    digitalWrite(_aIn2, LOW);
    digitalWrite(_bIn1, LOW);
    digitalWrite(_bIn2, LOW);
    delay(_dirChangeDelayMs);
  }

  // Ensure STBY is HIGH during operation
  if (!_stbyActive) {
    digitalWrite(_stbyPin, HIGH);
    _stbyActive = true;
  }

  if (!_swapChannels) {
    applyChannelRaw(_pwmA, _aIn1, _aIn2, leftSpeed, _invertLeft);
    applyChannelRaw(_pwmB, _bIn1, _bIn2, rightSpeed, _invertRight);
  } else {
    applyChannelRaw(_pwmA, _aIn1, _aIn2, rightSpeed, _invertRight);
    applyChannelRaw(_pwmB, _bIn1, _bIn2, leftSpeed, _invertLeft);
  }

  _leftSpeed  = leftSpeed;
  _rightSpeed = rightSpeed;
  _leftDir    = newLeftDir;
  _rightDir   = newRightDir;
}

void MotorControl::driveForward(uint8_t speed) {
  setSpeeds(static_cast<int16_t>(speed), static_cast<int16_t>(speed));
}

void MotorControl::driveBackward(uint8_t speed) {
  setSpeeds(-static_cast<int16_t>(speed), -static_cast<int16_t>(speed));
}

void MotorControl::driveLeftOnly(int16_t speed) {
  setSpeeds(speed, 0);
}

void MotorControl::driveRightOnly(int16_t speed) {
  setSpeeds(0, speed);
}

void MotorControl::pivotRight(uint8_t speed) {
  setSpeeds(static_cast<int16_t>(speed), -static_cast<int16_t>(speed));
}

void MotorControl::pivotLeft(uint8_t speed) {
  setSpeeds(-static_cast<int16_t>(speed), static_cast<int16_t>(speed));
}

void MotorControl::stopAndStandby() {
  analogWrite(_pwmA, 0);
  analogWrite(_pwmB, 0);
  digitalWrite(_aIn1, LOW);
  digitalWrite(_aIn2, LOW);
  digitalWrite(_bIn1, LOW);
  digitalWrite(_bIn2, LOW);
  digitalWrite(_stbyPin, LOW);

  _stbyActive = false;
  _leftSpeed  = 0;
  _rightSpeed = 0;
  _leftDir    = MotorDir::STOP;
  _rightDir   = MotorDir::STOP;
}

void MotorControl::brakeAndStandby(uint16_t brakeHoldMs) {
  if (_stbyActive) {
    analogWrite(_pwmA, 0);
    analogWrite(_pwmB, 0);
    digitalWrite(_aIn1, HIGH);
    digitalWrite(_aIn2, HIGH);
    digitalWrite(_bIn1, HIGH);
    digitalWrite(_bIn2, HIGH);
    if (brakeHoldMs > 0) {
      delay(brakeHoldMs);
    }
  }
  stopAndStandby();
}

void MotorControl::applyChannelRaw(uint8_t pwmPin, uint8_t in1Pin, uint8_t in2Pin,
                                   int16_t signedSpeed, bool invert) {
  if (invert) {
    signedSpeed = -signedSpeed;
  }

  if (signedSpeed > 0) {
    digitalWrite(in1Pin, HIGH);
    digitalWrite(in2Pin, LOW);
    analogWrite(pwmPin, static_cast<uint8_t>(signedSpeed));
  } else if (signedSpeed < 0) {
    digitalWrite(in1Pin, LOW);
    digitalWrite(in2Pin, HIGH);
    analogWrite(pwmPin, static_cast<uint8_t>(-signedSpeed));
  } else {
    // Stop channel (coast)
    analogWrite(pwmPin, 0);
    digitalWrite(in1Pin, LOW);
    digitalWrite(in2Pin, LOW);
  }
}
