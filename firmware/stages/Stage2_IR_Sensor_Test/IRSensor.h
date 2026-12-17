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
  IRSensor(const uint8_t pins[MAX_IR_SENSORS], uint8_t count = MAX_IR_SENSORS);

  // Configure pin directions safely (never calls pinMode on analog-only A6/A7)
  void begin(SensorReadMode mode = SensorReadMode::DIGITAL,
             bool activeHighOnDark = true,
             bool trackBlackLine = true,
             uint16_t defaultThreshold = 512);

  // Runtime configuration setters/getters
  void setReadMode(SensorReadMode mode);
  SensorReadMode getReadMode() const { return _mode; }

  void setActiveHighOnDark(bool activeHighOnDark) { _activeHighOnDark = activeHighOnDark; }
  bool isActiveHighOnDark() const { return _activeHighOnDark; }

  void setTrackBlackLine(bool trackBlackLine) { _trackBlackLine = trackBlackLine; }
  bool isTrackingBlackLine() const { return _trackBlackLine; }

  // Read all sensors once and update cached raw/dark/line-detected states
  void readAll();

  // Calibration helpers (for ADC-capable channels: A0-A3, A6, A7)
  void beginCalibration();
  void updateCalibration();
  void endCalibration(uint16_t minSpan = 100);
  bool isCalibrated() const { return _calibrated; }

  // Manual threshold getter/setter (useful for EEPROM load/save in Stages 3-4)
  uint16_t getThreshold(uint8_t index) const;
  void setThreshold(uint8_t index, uint16_t threshold);
  uint16_t getCalMin(uint8_t index) const;
  uint16_t getCalMax(uint8_t index) const;

  // Per-sensor query helpers (index 0 = IR1 leftmost .. 7 = IR8 rightmost)
  uint8_t  getCount() const { return _count; }
  uint8_t  getPin(uint8_t index) const;
  uint16_t getRawValue(uint8_t index) const;       // 0..1023 for ADC read, 0 or 1 for digital
  bool     isRawHigh(uint8_t index) const;         // Raw HIGH/LOW state (thresholded for A6/A7)
  bool     isDarkDetected(uint8_t index) const;    // true = black/dark surface under sensor
  bool     isLineDetected(uint8_t index) const;    // true = target line (black or white) detected
  uint16_t getNormalized(uint8_t index) const;     // 0..1000 (1000 = target line)
  uint8_t  getActiveCount() const;                 // Number of sensors detecting the target line
  uint8_t  getLineBitmask() const;                 // Bit 0 = IR1 .. Bit 7 = IR8

  // Pin capability helpers for Arduino Nano (ATmega328P)
  static bool isAnalogOnlyPin(uint8_t pin);
  static bool isAdcCapablePin(uint8_t pin);
  static void printPinName(Stream& out, uint8_t pin);

  // Visualization helpers
  void formatVisualBar(char* outBuf, size_t bufLen) const;  // "LEFT  [0 0 0 1 1 0 0 0]  RIGHT"
  void printSerialReport(Stream& out) const;

 private:
  uint8_t        _pins[MAX_IR_SENSORS];
  uint8_t        _count;
  SensorReadMode _mode;
  bool           _activeHighOnDark;
  bool           _trackBlackLine;
  bool           _calibrated;

  uint16_t _rawValues[MAX_IR_SENSORS];
  bool     _rawHigh[MAX_IR_SENSORS];
  bool     _isDark[MAX_IR_SENSORS];
  bool     _isLine[MAX_IR_SENSORS];

  uint16_t _calMin[MAX_IR_SENSORS];
  uint16_t _calMax[MAX_IR_SENSORS];
  uint16_t _threshold[MAX_IR_SENSORS];
};

#endif  // IR_SENSOR_H
