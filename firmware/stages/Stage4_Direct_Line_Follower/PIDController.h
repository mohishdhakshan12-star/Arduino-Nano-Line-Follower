#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

#include <Arduino.h>

class PIDController {
 public:
  PIDController(float kp, float ki, float kd);

  void reset();
  float compute(float error, uint16_t dtMs);

 private:
  float _kp;
  float _ki;
  float _kd;
  float _integralLimit;
  float _integral;
  float _lastError;
  bool  _hasLastError;
};

#endif  // PID_CONTROLLER_H
