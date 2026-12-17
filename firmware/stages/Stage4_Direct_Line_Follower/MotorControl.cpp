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
      _leftSpeed(0),
      _rightSpeed(0) {}

void MotorControl::begin() {
  digitalWrite(_stbyPin, LOW);
  pinMode(_stbyPin, OUTPUT);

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
}

void MotorControl::setDirectionConfig(bool invertLeft, bool invertRight, bool swapChannels) {
  _invertLeft   = invertLeft;
  _invertRight  = invertRight;
  _swapChannels = swapChannels;
}

void MotorControl::setSpeeds(int16_t leftSpeed, int16_t rightSpeed) {
  leftSpeed  = constrain(leftSpeed, -255, 255);
  rightSpeed = constrain(rightSpeed, -255, 255);

  if (leftSpeed == 0 && rightSpeed == 0) {
    stopAndStandby();
    return;
  }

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
    analogWrite(pwmPin, 0);
    digitalWrite(in1Pin, LOW);
    digitalWrite(in2Pin, LOW);
  }
}
