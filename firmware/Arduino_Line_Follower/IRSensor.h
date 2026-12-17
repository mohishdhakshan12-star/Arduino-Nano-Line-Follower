#ifndef IR_SENSOR_H
#define IR_SENSOR_H

#include <Arduino.h>

constexpr uint8_t MAX_IR_SENSORS = 8;

enum class SensorReadMode : uint8_t {
  DIGITAL = 0,
  ANALOG  = 1
};

class IRSensor {
 public:
  IRSensor(const uint8_t pins[MAX_IR_SENSORS],
           const int16_t weights[MAX_IR_SENSORS],
           uint8_t count = MAX_IR_SENSORS);

  void begin(SensorReadMode mode = SensorReadMode::ANALOG,
             bool activeHighOnDark = true,
             bool trackBlackLine = true,
             uint16_t defaultThreshold = 512);

  void setReadMode(SensorReadMode mode);
  SensorReadMode getReadMode() const { return _mode; }

  void setActiveHighOnDark(bool activeHighOnDark) { _activeHighOnDark = activeHighOnDark; }
  bool isActiveHighOnDark() const { return _activeHighOnDark; }

  void setTrackBlackLine(bool trackBlackLine) { _trackBlackLine = trackBlackLine; }
  bool isTrackingBlackLine() const { return _trackBlackLine; }

  void setAutoLineColor(bool enable) { _autoLineColor = enable; }
  bool isAutoLineColor() const { return _autoLineColor; }

  // Immediately sample sensors and lock Black-on-White vs White-on-Black before moving
  void detectInitialPolarity();

  void readAll();

  // Weighted line position calculation (-35.0 = leftmost .. +35.0 = rightmost)
  bool calculateLinePosition(float& outPosition) const;

  // Calibration helpers
  void beginCalibration();
  void updateCalibration();
  void endCalibration(uint16_t minSpan = 100);
  bool isCalibrated() const { return _calibrated; }

  uint16_t getThreshold(uint8_t index) const;
  void setThreshold(uint8_t index, uint16_t threshold);
  uint16_t getCalMin(uint8_t index) const;
  uint16_t getCalMax(uint8_t index) const;

  uint8_t  getCount() const { return _count; }
  uint8_t  getPin(uint8_t index) const;
  uint16_t getRawValue(uint8_t index) const;
  bool     isRawHigh(uint8_t index) const;
  bool     isLineDetected(uint8_t index) const;
  uint16_t getNormalized(uint8_t index) const;
  uint8_t  getActiveCount() const;
  uint8_t  getLineBitmask() const;

  static bool isAnalogOnlyPin(uint8_t pin);
  static bool isAdcCapablePin(uint8_t pin);

 private:
  uint8_t        _pins[MAX_IR_SENSORS];
  int16_t        _weights[MAX_IR_SENSORS];
  uint8_t        _count;
  SensorReadMode _mode;
  bool           _activeHighOnDark;
  bool           _trackBlackLine;
  bool           _autoLineColor;
  bool           _calibrated;
  bool           _pendingBlackLine;
  uint32_t       _polarityFlipStartMs;

  uint16_t _rawValues[MAX_IR_SENSORS];
  bool     _rawHigh[MAX_IR_SENSORS];
  bool     _isDark[MAX_IR_SENSORS];
  bool     _isLine[MAX_IR_SENSORS];
  bool     _sensorEnabled[MAX_IR_SENSORS];

  uint16_t _calMin[MAX_IR_SENSORS];
  uint16_t _calMax[MAX_IR_SENSORS];
  uint16_t _threshold[MAX_IR_SENSORS];
};

#endif  // IR_SENSOR_H
