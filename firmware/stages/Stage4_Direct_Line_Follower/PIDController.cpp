#include "PIDController.h"

PIDController::PIDController(float kp, float ki, float kd)
    : _kp(kp),
      _ki(ki),
      _kd(kd),
      _integralLimit(150.0f),
      _integral(0.0f),
      _lastError(0.0f),
      _hasLastError(false) {}

void PIDController::reset() {
  _integral     = 0.0f;
  _lastError    = 0.0f;
  _hasLastError = false;
}

float PIDController::compute(float error, uint16_t dtMs) {
  const uint16_t clampedDt = (dtMs < 1U) ? 1U : (dtMs > 100U ? 100U : dtMs);
  const float dtRatio = static_cast<float>(clampedDt) / 10.0f;

  const float pTerm = _kp * error;

  if (_ki > 0.0f) {
    _integral += error * dtRatio;
    const float maxInt = _integralLimit / _ki;
    _integral = constrain(_integral, -maxInt, maxInt);
  } else {
    _integral = 0.0f;
  }
  const float iTerm = _ki * _integral;

  float dTerm = 0.0f;
  if (_hasLastError) {
    dTerm = _kd * ((error - _lastError) / dtRatio);
  }
  _lastError    = error;
  _hasLastError = true;

  return pTerm + iTerm + dTerm;
}
