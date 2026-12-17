#include "IRSensor.h"

IRSensor::IRSensor(const uint8_t pins[MAX_IR_SENSORS], uint8_t count)
    : _count(count > MAX_IR_SENSORS ? MAX_IR_SENSORS : count),
      _mode(SensorReadMode::DIGITAL),
      _activeHighOnDark(true),
      _trackBlackLine(true),
      _calibrated(false) {
  for (uint8_t i = 0; i < MAX_IR_SENSORS; i++) {
    _pins[i]      = (i < _count) ? pins[i] : 0;
    _rawValues[i] = 0;
    _rawHigh[i]   = false;
    _isDark[i]    = false;
    _isLine[i]    = false;
    _calMin[i]    = 0;
    _calMax[i]    = 1023;
    _threshold[i] = 512;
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

void IRSensor::printPinName(Stream& out, uint8_t pin) {
#if NUM_ANALOG_INPUTS >= 8
  if (pin >= A0 && pin <= A7) {
    out.print('A');
    out.print(pin - A0);
    return;
  }
#elif NUM_ANALOG_INPUTS >= 6
  if (pin >= A0 && pin <= A5) {
    out.print('A');
    out.print(pin - A0);
    return;
  }
#endif
  out.print('D');
  out.print(pin);
}

void IRSensor::begin(SensorReadMode mode,
                     bool activeHighOnDark,
                     bool trackBlackLine,
                     uint16_t defaultThreshold) {
  _mode             = mode;
  _activeHighOnDark = activeHighOnDark;
  _trackBlackLine   = trackBlackLine;
  _calibrated       = false;

  for (uint8_t i = 0; i < _count; i++) {
    _threshold[i] = defaultThreshold;
    _calMin[i]    = 0;
    _calMax[i]    = 1023;
    // Never call pinMode() on analog-only pins A6/A7 on ATmega328P
    if (!isAnalogOnlyPin(_pins[i])) {
      pinMode(_pins[i], INPUT);
    }
  }
}

void IRSensor::setReadMode(SensorReadMode mode) {
  _mode = mode;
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
                        (_mode == SensorReadMode::ANALOG && isAdcCapablePin(pin));

    if (useAdc) {
      const uint16_t adc = static_cast<uint16_t>(analogRead(pin));
      _rawValues[i] = adc;
      _rawHigh[i]   = (adc >= _threshold[i]);
    } else {
      const int level = digitalRead(pin);
      _rawValues[i] = (level == HIGH) ? 1 : 0;
      _rawHigh[i]   = (level == HIGH);
    }

    _isDark[i] = _activeHighOnDark ? _rawHigh[i] : !_rawHigh[i];
    _isLine[i] = _trackBlackLine ? _isDark[i] : !_isDark[i];
  }
}

void IRSensor::beginCalibration() {
  _calibrated = false;
  for (uint8_t i = 0; i < _count; i++) {
    _calMin[i] = 1023;
    _calMax[i] = 0;
  }
}

void IRSensor::updateCalibration() {
  for (uint8_t i = 0; i < _count; i++) {
    const uint8_t pin = _pins[i];
    if (isAdcCapablePin(pin)) {
      const uint16_t val = static_cast<uint16_t>(analogRead(pin));
      if (val < _calMin[i]) _calMin[i] = val;
      if (val > _calMax[i]) _calMax[i] = val;
    }
  }
}

void IRSensor::endCalibration(uint16_t minSpan) {
  bool anyCalibrated = false;
  for (uint8_t i = 0; i < _count; i++) {
    if (isAdcCapablePin(_pins[i]) && _calMax[i] > _calMin[i] &&
        (_calMax[i] - _calMin[i]) >= minSpan) {
      _threshold[i] = static_cast<uint16_t>((static_cast<uint32_t>(_calMin[i]) + _calMax[i]) / 2U);
      anyCalibrated = true;
    } else {
      // Keep safe default midpoint if channel is digital-only or saw insufficient contrast
      _calMin[i]    = 0;
      _calMax[i]    = 1023;
      _threshold[i] = 512;
    }
  }
  _calibrated = anyCalibrated;
}

uint16_t IRSensor::getThreshold(uint8_t index) const {
  return (index < _count) ? _threshold[index] : 512;
}

void IRSensor::setThreshold(uint8_t index, uint16_t threshold) {
  if (index < _count) {
    _threshold[index] = constrain(threshold, 0U, 1023U);
  }
}

uint16_t IRSensor::getCalMin(uint8_t index) const {
  return (index < _count) ? _calMin[index] : 0;
}

uint16_t IRSensor::getCalMax(uint8_t index) const {
  return (index < _count) ? _calMax[index] : 1023;
}

uint8_t IRSensor::getPin(uint8_t index) const {
  return (index < _count) ? _pins[index] : 0;
}

uint16_t IRSensor::getRawValue(uint8_t index) const {
  return (index < _count) ? _rawValues[index] : 0;
}

bool IRSensor::isRawHigh(uint8_t index) const {
  return (index < _count) ? _rawHigh[index] : false;
}

bool IRSensor::isDarkDetected(uint8_t index) const {
  return (index < _count) ? _isDark[index] : false;
}

bool IRSensor::isLineDetected(uint8_t index) const {
  return (index < _count) ? _isLine[index] : false;
}

uint16_t IRSensor::getNormalized(uint8_t index) const {
  if (index >= _count) return 0;

  const uint8_t pin = _pins[index];
  const bool useAdc = isAnalogOnlyPin(pin) ||
                      (_mode == SensorReadMode::ANALOG && isAdcCapablePin(pin));

  if (!useAdc || !_calibrated || _calMax[index] <= _calMin[index]) {
    return _isLine[index] ? 1000 : 0;
  }

  // Map raw ADC to 0..1000 where 1000 represents a strong target-line detection
  int32_t clamped = constrain(static_cast<int32_t>(_rawValues[index]),
                              static_cast<int32_t>(_calMin[index]),
                              static_cast<int32_t>(_calMax[index]));
  int32_t norm = ((clamped - _calMin[index]) * 1000L) / (_calMax[index] - _calMin[index]);

  const bool highMeansLine = (_activeHighOnDark == _trackBlackLine);
  if (!highMeansLine) {
    norm = 1000L - norm;
  }
  return static_cast<uint16_t>(constrain(norm, 0L, 1000L));
}

uint8_t IRSensor::getActiveCount() const {
  uint8_t active = 0;
  for (uint8_t i = 0; i < _count; i++) {
    if (_isLine[i]) active++;
  }
  return active;
}

uint8_t IRSensor::getLineBitmask() const {
  uint8_t mask = 0;
  for (uint8_t i = 0; i < _count; i++) {
    if (_isLine[i]) {
      mask |= static_cast<uint8_t>(1U << i);
    }
  }
  return mask;
}

void IRSensor::formatVisualBar(char* outBuf, size_t bufLen) const {
  // Expected output: "LEFT  [0 0 0 1 1 0 0 0]  RIGHT" (30 chars + NUL)
  if (bufLen < 32) {
    if (bufLen > 0) outBuf[0] = '\0';
    return;
  }

  uint8_t pos = 0;
  const char prefix[] = "LEFT  [";
  for (uint8_t i = 0; prefix[i] != '\0'; i++) {
    outBuf[pos++] = prefix[i];
  }

  for (uint8_t i = 0; i < _count; i++) {
    outBuf[pos++] = _isLine[i] ? '1' : '0';
    if (i < _count - 1) {
      outBuf[pos++] = ' ';
    }
  }

  const char suffix[] = "]  RIGHT";
  for (uint8_t i = 0; suffix[i] != '\0'; i++) {
    outBuf[pos++] = suffix[i];
  }
  outBuf[pos] = '\0';
}

void IRSensor::printSerialReport(Stream& out) const {
  // 1. Sensor headers & physical pin labels
  out.println(F("------------------------------------------------------------"));
  out.print(F("PIN: "));
  for (uint8_t i = 0; i < _count; i++) {
    printPinName(out, _pins[i]);
    out.print('\t');
  }
  out.println();

  out.println(F("IR : IR1\tIR2\tIR3\tIR4\tIR5\tIR6\tIR7\tIR8"));

  // 2. Raw readings (ADC 0..1023 for analog channels, HIGH/LOW for digital channels)
  out.print(F("RAW: "));
  for (uint8_t i = 0; i < _count; i++) {
    const uint8_t pin = _pins[i];
    const bool showAdc = isAnalogOnlyPin(pin) ||
                         (_mode == SensorReadMode::ANALOG && isAdcCapablePin(pin));
    if (showAdc) {
      out.print(_rawValues[i]);
    } else {
      out.print(_rawHigh[i] ? F("HIGH") : F("LOW"));
    }
    out.print('\t');
  }
  out.println();

  // 3. Surface classification (BLK = Black/Dark, WHT = White/Light)
  out.print(F("SRF: "));
  for (uint8_t i = 0; i < _count; i++) {
    out.print(_isDark[i] ? F("BLK") : F("WHT"));
    out.print('\t');
  }
  out.println();

  // 4. Target line detection binary row (1 = line detected, 0 = background)
  out.print(F("DET: "));
  for (uint8_t i = 0; i < _count; i++) {
    out.print(_isLine[i] ? '1' : '0');
    out.print('\t');
  }
  out.println();

  // 5. Visual bar representation
  char visualBuf[36];
  formatVisualBar(visualBuf, sizeof(visualBuf));
  out.println(visualBuf);

  // 6. Summary line
  const uint8_t active = getActiveCount();
  out.print(F("Mode: "));
  out.print(_mode == SensorReadMode::ANALOG ? F("ANALOG") : F("DIGITAL"));
  out.print(F(" | Polarity: "));
  out.print(_activeHighOnDark ? F("HIGH=BLACK") : F("LOW=BLACK"));
  out.print(F(" | Target: "));
  out.print(_trackBlackLine ? F("BLACK LINE") : F("WHITE LINE"));
  out.print(F(" | Active: "));
  out.print(active);
  out.print(F("/"));
  out.println(_count);
}
