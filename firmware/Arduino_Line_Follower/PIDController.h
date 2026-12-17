#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

#include <Arduino.h>

class PIDController {
 public:
  PIDController(float kp = 3.0f, float ki = 0.0f, float kd = 15.0f);

  void setGains(float kp, float ki, float kd);
  void setIntegralLimit(float limit) { _integralLimit = (limit > 0.0f) ? limit : 100.0f; }

  void reset();

  // Compute signed steering correction from position error (-35..+35).
  // dtMs is elapsed milliseconds since previous update (normalized around 10 ms tick).
  float compute(float error, uint16_t dtMs);

  float getLastError() const { return _lastError; }
  float getIntegral() const { return _integral; }

 private:
  float _kp;
  float _ki;
  float _kd;
  float _integralLimit;

  float _integral;
  float _lastError;
  float _filteredD;
  bool  _hasLastError;
};

#endif  // PID_CONTROLLER_H
