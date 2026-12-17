#include "PIDController.h"

PIDController::PIDController(float kp, float ki, float kd)
    : _kp(kp),
      _ki(ki),
      _kd(kd),
      _integralLimit(18.0f),
      _integral(0.0f),
      _lastError(0.0f),
      _filteredD(0.0f),
      _hasLastError(false) {}

void PIDController::setGains(float kp, float ki, float kd) {
  _kp = kp;
  _ki = ki;
  _kd = kd;
  if (_ki <= 0.0f) {
    _integral = 0.0f;
  }
}

void PIDController::reset() {
  _integral     = 0.0f;
  _lastError    = 0.0f;
  _filteredD    = 0.0f;
  _hasLastError = false;
}

float PIDController::compute(float error, uint16_t dtMs) {
  // Normalize dt around a 10 ms control tick
  const uint16_t clampedDt = (dtMs < 1U) ? 1U : (dtMs > 100U ? 100U : dtMs);
  const float dtRatio = static_cast<float>(clampedDt) / 10.0f;

  // Progressive proportional term: calm near center (no wobble), strong past |error| > 15
  const float absErr = fabsf(error);
  float pTerm = _kp * error;
  if (absErr > 15.0f) {
    pTerm += 0.08f * error * (absErr - 15.0f);
  }

  // Conditional integral (unused when Ki == 0)
  if (_ki > 0.0f) {
    if (absErr < 18.0f) {
      _integral += error * dtRatio;
      const float maxInt = _integralLimit / _ki;
      _integral = constrain(_integral, -maxInt, maxInt);
    } else {
      _integral *= 0.85f;
    }
  } else {
    _integral = 0.0f;
  }
  const float iTerm = _ki * _integral;

  // 55/45 noise-smoothed derivative at 8 ms loop -> damps curves cleanly without sensor chatter
  if (_hasLastError) {
    const float rawD = _kd * ((error - _lastError) / dtRatio);
    _filteredD = 0.7f * rawD + 0.3f * _filteredD;
  } else {
    _filteredD = 0.0f;
  }
  _filteredD = constrain(_filteredD, -160.0f, 160.0f);  // Headroom so Kd can brake hard at high speed

  _lastError    = error;
  _hasLastError = true;

  return pTerm + iTerm + _filteredD;
}
