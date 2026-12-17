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
      _dirChangeDelayMs(0),
      _maxSlewStep(0),
      _leftSpeed(0),
      _rightSpeed(0),
      _leftDir(MotorDir::STOP),
      _rightDir(MotorDir::STOP) {}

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
  _leftDir    = MotorDir::STOP;
  _rightDir   = MotorDir::STOP;
}

void MotorControl::setDirectionConfig(bool invertLeft, bool invertRight, bool swapChannels) {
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

int16_t MotorControl::slewStepValue(int16_t current, int16_t target, uint8_t maxStep) {
  if (maxStep == 0) {
    return target;
  }
  const int16_t step = static_cast<int16_t>(maxStep);
  // Force a zero-crossing coast step on direction reversal to curb inductive spikes
  if ((current > 0 && target < 0) || (current < 0 && target > 0)) {
    const int16_t zeroed = (current > 0) ? (current - step) : (current + step);
    if ((current > 0 && zeroed <= 0) || (current < 0 && zeroed >= 0)) {
      return 0;
    }
    return zeroed;
  }
  const int16_t diff = target - current;
  if (diff > step)  return current + step;
  if (diff < -step) return current - step;
  return target;
}

void MotorControl::stepToward(int16_t targetLeft, int16_t targetRight, uint8_t stepSize) {
  targetLeft  = constrain(targetLeft, -255, 255);
  targetRight = constrain(targetRight, -255, 255);
  const int16_t nextLeft  = slewStepValue(_leftSpeed, targetLeft, stepSize);
  const int16_t nextRight = slewStepValue(_rightSpeed, targetRight, stepSize);

  const uint8_t savedSlew = _maxSlewStep;
  _maxSlewStep = 0;  // Slew already computed above; apply exact stepped values
  setSpeeds(nextLeft, nextRight);
  _maxSlewStep = savedSlew;
}

void MotorControl::setSpeeds(int16_t leftSpeed, int16_t rightSpeed) {
  leftSpeed  = constrain(leftSpeed, -255, 255);
  rightSpeed = constrain(rightSpeed, -255, 255);

  if (_maxSlewStep > 0) {
    leftSpeed  = slewStepValue(_leftSpeed, leftSpeed, _maxSlewStep);
    rightSpeed = slewStepValue(_rightSpeed, rightSpeed, _maxSlewStep);
  }

  if (leftSpeed == 0 && rightSpeed == 0) {
    stopAndStandby();
    return;
  }

  const MotorDir newLeftDir  = directionOf(leftSpeed);
  const MotorDir newRightDir = directionOf(rightSpeed);

  const bool leftReversing =
      (_leftDir != MotorDir::STOP && newLeftDir != MotorDir::STOP && _leftDir != newLeftDir);
  const bool rightReversing =
      (_rightDir != MotorDir::STOP && newRightDir != MotorDir::STOP && _rightDir != newRightDir);

  if (leftReversing || rightReversing) {
    analogWrite(_pwmA, 0);
    analogWrite(_pwmB, 0);
    digitalWrite(_aIn1, LOW);
    digitalWrite(_aIn2, LOW);
    digitalWrite(_bIn1, LOW);
    digitalWrite(_bIn2, LOW);
    if (_dirChangeDelayMs > 0) {
      delay(_dirChangeDelayMs);
    } else {
      delayMicroseconds(300);  // Brief coast dead-time prevents shoot-through current spikes
    }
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

// TB6612FNG short brake (IN1 = IN2 = HIGH, PWM = 255): shorts the motor terminals so the wheels
// stop almost instantly instead of coasting. STBY stays HIGH so the next setSpeeds() resumes at once.
void MotorControl::shortBrake() {
  if (!_stbyActive) {
    digitalWrite(_stbyPin, HIGH);
    _stbyActive = true;
  }
  digitalWrite(_aIn1, HIGH);
  digitalWrite(_aIn2, HIGH);
  digitalWrite(_bIn1, HIGH);
  digitalWrite(_bIn2, HIGH);
  analogWrite(_pwmA, 255);
  analogWrite(_pwmB, 255);
  _leftSpeed  = 0;
  _rightSpeed = 0;
  _leftDir    = MotorDir::STOP;
  _rightDir   = MotorDir::STOP;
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
