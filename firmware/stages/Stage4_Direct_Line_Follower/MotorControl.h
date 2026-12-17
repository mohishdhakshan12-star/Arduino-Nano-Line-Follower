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

  void begin();
  void setDirectionConfig(bool invertLeft, bool invertRight, bool swapChannels = false);
  void setSpeeds(int16_t leftSpeed, int16_t rightSpeed);
  void stopAndStandby();

 private:
  void applyChannelRaw(uint8_t pwmPin, uint8_t in1Pin, uint8_t in2Pin,
                       int16_t signedSpeed, bool invert);

  const uint8_t _pwmA;
  const uint8_t _aIn1;
  const uint8_t _aIn2;
  const uint8_t _pwmB;
  const uint8_t _bIn1;
  const uint8_t _bIn2;
  const uint8_t _stbyPin;

  bool    _invertLeft;
  bool    _invertRight;
  bool    _swapChannels;
  bool    _stbyActive;
  int16_t _leftSpeed;
  int16_t _rightSpeed;
};

#endif  // MOTOR_CONTROL_H
