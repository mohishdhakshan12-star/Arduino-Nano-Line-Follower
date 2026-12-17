#include "IRSensor.h"

IRSensor::IRSensor(const uint8_t pins[MAX_IR_SENSORS],
                   const int16_t weights[MAX_IR_SENSORS],
                   uint8_t count)
    : _count(count > MAX_IR_SENSORS ? MAX_IR_SENSORS : count),
      _useAnalogRead(true),
      _activeHighOnDark(true),
      _trackBlackLine(true),
      _threshold(512) {
  for (uint8_t i = 0; i < MAX_IR_SENSORS; i++) {
    _pins[i]      = (i < _count) ? pins[i] : 0;
    _weights[i]   = (i < _count) ? weights[i] : 0;
    _rawValues[i] = 0;
    _isLine[i]    = false;
  }
}

bool IRSensor::isAnalogOnlyPin(uint8_t pin) {
#if NUM_ANALOG_INPUTS >= 8
  return (pin == A6 || pin == A7);
#else
  (void)pin;
  return false;
#endif
}

bool IRSensor::isAdcCapablePin(uint8_t pin) {
#if NUM_ANALOG_INPUTS >= 8
  return (pin >= A0 && pin <= A7);
#elif NUM_ANALOG_INPUTS >= 6
  return (pin >= A0 && pin <= A5);
#else
  (void)pin;
  return false;
#endif
}

void IRSensor::begin(bool useAnalogRead,
                     bool activeHighOnDark,
                     bool trackBlackLine,
                     uint16_t threshold) {
  _useAnalogRead    = useAnalogRead;
  _activeHighOnDark = activeHighOnDark;
  _trackBlackLine   = trackBlackLine;
  _threshold        = threshold;

  for (uint8_t i = 0; i < _count; i++) {
    if (!isAnalogOnlyPin(_pins[i])) {
      pinMode(_pins[i], INPUT);
    }
  }
}

void IRSensor::readAll() {
  for (uint8_t i = 0; i < _count; i++) {
    const uint8_t pin = _pins[i];
    const bool useAdc = isAnalogOnlyPin(pin) ||
                        (_useAnalogRead && isAdcCapablePin(pin));
    bool rawHigh = false;
    if (useAdc) {
      const uint16_t adc = static_cast<uint16_t>(analogRead(pin));
      _rawValues[i] = adc;
      rawHigh       = (adc >= _threshold);
    } else {
      const int level = digitalRead(pin);
      _rawValues[i] = (level == HIGH) ? 1 : 0;
      rawHigh       = (level == HIGH);
    }

    const bool isDark = _activeHighOnDark ? rawHigh : !rawHigh;
    _isLine[i]        = _trackBlackLine ? isDark : !isDark;
  }
}

bool IRSensor::calculateLinePosition(float& outPosition) const {
  int32_t weightedSum = 0;
  uint8_t activeCount = 0;

  for (uint8_t i = 0; i < _count; i++) {
    if (_isLine[i]) {
      weightedSum += _weights[i];
      activeCount++;
    }
  }

  if (activeCount == 0) {
    return false;
  }

  outPosition = static_cast<float>(weightedSum) / static_cast<float>(activeCount);
  return true;
}

bool IRSensor::isLineDetected(uint8_t index) const {
  return (index < _count) ? _isLine[index] : false;
}

uint8_t IRSensor::getActiveCount() const {
  uint8_t active = 0;
  for (uint8_t i = 0; i < _count; i++) {
    if (_isLine[i]) active++;
  }
  return active;
}

uint16_t IRSensor::getRawValue(uint8_t index) const {
  return (index < _count) ? _rawValues[index] : 0;
}
