#ifndef IR_SENSOR_H
#define IR_SENSOR_H

#include <Arduino.h>

constexpr uint8_t MAX_IR_SENSORS = 8;

class IRSensor {
 public:
  IRSensor(const uint8_t pins[MAX_IR_SENSORS],
           const int16_t weights[MAX_IR_SENSORS],
           uint8_t count = MAX_IR_SENSORS);

  void begin(bool useAnalogRead,
             bool activeHighOnDark,
             bool trackBlackLine,
             uint16_t threshold);

  void readAll();
  bool calculateLinePosition(float& outPosition) const;

  bool     isLineDetected(uint8_t index) const;
  uint8_t  getActiveCount() const;
  uint16_t getRawValue(uint8_t index) const;

  static bool isAnalogOnlyPin(uint8_t pin);
  static bool isAdcCapablePin(uint8_t pin);

 private:
  uint8_t  _pins[MAX_IR_SENSORS];
  int16_t  _weights[MAX_IR_SENSORS];
  uint8_t  _count;
  bool     _useAnalogRead;
  bool     _activeHighOnDark;
  bool     _trackBlackLine;
  uint16_t _threshold;

  uint16_t _rawValues[MAX_IR_SENSORS];
  bool     _isLine[MAX_IR_SENSORS];
};

#endif  // IR_SENSOR_H
