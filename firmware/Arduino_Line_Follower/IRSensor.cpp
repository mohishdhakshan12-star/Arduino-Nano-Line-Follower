#include "IRSensor.h"

IRSensor::IRSensor(const uint8_t pins[MAX_IR_SENSORS],
                   const int16_t weights[MAX_IR_SENSORS],
                   uint8_t count)
    : _count(count > MAX_IR_SENSORS ? MAX_IR_SENSORS : count),
      _mode(SensorReadMode::ANALOG),
      _activeHighOnDark(true),
      _trackBlackLine(true),
      _autoLineColor(true),
      _calibrated(false),
      _pendingBlackLine(true),
      _polarityFlipStartMs(0) {
  for (uint8_t i = 0; i < MAX_IR_SENSORS; i++) {
    _pins[i]      = (i < _count) ? pins[i] : 0;
    _weights[i]   = (i < _count) ? weights[i] : 0;
    _rawValues[i] = 0;
    _rawHigh[i]       = false;
    _isDark[i]        = false;
    _isLine[i]        = false;
    _sensorEnabled[i] = true;
    _calMin[i]        = 0;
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

void IRSensor::begin(SensorReadMode mode,
                     bool activeHighOnDark,
                     bool trackBlackLine,
                     uint16_t defaultThreshold) {
  _mode                = mode;
  _activeHighOnDark    = activeHighOnDark;
  _trackBlackLine      = trackBlackLine;
  _pendingBlackLine    = trackBlackLine;
  _polarityFlipStartMs = 0;
  _calibrated          = false;

  for (uint8_t i = 0; i < _count; i++) {
    _threshold[i]     = defaultThreshold;
    _calMin[i]        = 0;
    _calMax[i]        = 1023;
    _sensorEnabled[i] = true;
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

void IRSensor::detectInitialPolarity() {
  // Sample every enabled sensor (analog AND digital) and take a minority vote: the line is
  // always the minority colour under the bar when the bot is placed on it.
  //   few dark sensors  (<= half-1) -> dark line on a light floor  (black line)
  //   many dark sensors (>= half+1) -> light line on a dark floor  (white line)
  readAll();

  if (_autoLineColor) {
    uint8_t enabled = 0;
    uint8_t dark    = 0;
    for (uint8_t i = 0; i < _count; i++) {
      if (!_sensorEnabled[i]) continue;
      enabled++;
      if (_isDark[i]) dark++;
    }

    if (enabled >= 5) {
      const uint8_t half = static_cast<uint8_t>(enabled / 2U);
      if (dark >= half + 1U && dark < enabled) {
        _trackBlackLine = false;  // White line on black floor
      } else if (dark >= 1U && dark + 1U <= half) {
        _trackBlackLine = true;   // Black line on white floor
      }
      _pendingBlackLine    = _trackBlackLine;
      _polarityFlipStartMs = 0;
    }
  }
  readAll();
}

void IRSensor::readAll() {
  uint8_t analogDarkCount = 0;
  uint8_t analogTotal     = 0;
  int8_t  firstAnalogIdx  = -1;
  int8_t  lastAnalogIdx   = -1;
  uint16_t minDarkNorm    = 1000;
  uint16_t maxDarkNorm    = 0;
  uint16_t darkNorm[MAX_IR_SENSORS];

  for (uint8_t i = 0; i < _count; i++) {
    const uint8_t pin = _pins[i];
    const bool isAdc  = isAdcCapablePin(pin);
    const bool useAdc = isAnalogOnlyPin(pin) ||
                        (_mode == SensorReadMode::ANALOG && isAdc);
    darkNorm[i] = 0;

    if (useAdc) {
      const uint16_t adc = static_cast<uint16_t>(analogRead(pin));
      _rawValues[i] = adc;
      _rawHigh[i]   = (adc >= _threshold[i]);
      if (_calibrated && _calMax[i] > _calMin[i]) {
        int32_t c = constrain(static_cast<int32_t>(adc),
                              static_cast<int32_t>(_calMin[i]),
                              static_cast<int32_t>(_calMax[i]));
        int32_t n = ((c - _calMin[i]) * 1000L) / (_calMax[i] - _calMin[i]);
        if (!_activeHighOnDark) n = 1000L - n;
        darkNorm[i] = static_cast<uint16_t>(constrain(n, 0L, 1000L));
      }
    } else {
      const int level = digitalRead(pin);
      _rawValues[i] = (level == HIGH) ? 1 : 0;
      _rawHigh[i]   = (level == HIGH);
    }

    _isDark[i] = _activeHighOnDark ? _rawHigh[i] : !_rawHigh[i];
    if (isAdc) {
      analogTotal++;
      if (firstAnalogIdx < 0) firstAnalogIdx = static_cast<int8_t>(i);
      lastAnalogIdx = static_cast<int8_t>(i);
      if (darkNorm[i] < minDarkNorm) minDarkNorm = darkNorm[i];
      if (darkNorm[i] > maxDarkNorm) maxDarkNorm = darkNorm[i];
      if (_isDark[i]) analogDarkCount++;
    }
  }

  // Relative-contrast fallback for lower-reflectance White-on-Black surfaces (e.g., matte black
  // reading below the fixed Black-on-White midpoint while still clearly darker than white tape)
  if (_calibrated && analogTotal >= 5 && analogDarkCount == 0 &&
      (maxDarkNorm - minDarkNorm) >= 240U && maxDarkNorm >= 280U) {
    const uint16_t midNorm = static_cast<uint16_t>((minDarkNorm + maxDarkNorm) / 2U);
    analogDarkCount = 0;
    for (uint8_t i = 0; i < _count; i++) {
      if (isAdcCapablePin(_pins[i])) {
        _isDark[i] = (darkNorm[i] >= midNorm);
        if (_isDark[i]) analogDarkCount++;
      }
    }
  }

  // Symmetric outer-edge polarity rule over the WHOLE bar (all enabled sensors, IR1..IR8):
  // Only switch surface polarity when BOTH outermost sensors agree on the background colour
  // — prevents a corner bar (one side only) or simultaneous Black/White squares from flipping it.
  //   outer pair dark  + some light sensors -> dark floor,  light line -> white-on-black
  //   outer pair light + a few dark sensors -> light floor, dark line  -> black-on-white
  int8_t  firstEn  = -1;
  int8_t  lastEn   = -1;
  uint8_t enabledN = 0;
  uint8_t darkAll  = 0;
  for (uint8_t i = 0; i < _count; i++) {
    if (!_sensorEnabled[i]) continue;
    enabledN++;
    if (firstEn < 0) firstEn = static_cast<int8_t>(i);
    lastEn = static_cast<int8_t>(i);
    if (_isDark[i]) darkAll++;
  }

  if (_autoLineColor && enabledN >= 5 && firstEn >= 0 && lastEn >= 0) {
    const bool firstDark = _isDark[firstEn];
    const bool lastDark  = _isDark[lastEn];

    bool hasCandidate = false;
    bool candidateBlack = _trackBlackLine;
    if (firstDark && lastDark && darkAll >= 3 && darkAll < enabledN) {
      hasCandidate   = true;
      candidateBlack = false;
    } else if (!firstDark && !lastDark && darkAll >= 1 && darkAll <= 3) {
      hasCandidate   = true;
      candidateBlack = true;
    }

    if (hasCandidate && candidateBlack != _trackBlackLine) {
      const uint32_t now = millis() | 1UL;
      if (_polarityFlipStartMs == 0 || _pendingBlackLine != candidateBlack) {
        _pendingBlackLine    = candidateBlack;
        _polarityFlipStartMs = now;
      } else if ((now - _polarityFlipStartMs) >= 10UL) {
        _trackBlackLine      = candidateBlack;
        _polarityFlipStartMs = 0;
      }
    } else {
      _pendingBlackLine    = _trackBlackLine;
      _polarityFlipStartMs = 0;
    }
  }

  for (uint8_t i = 0; i < _count; i++) {
    _isLine[i] = _sensorEnabled[i] ? (_trackBlackLine ? _isDark[i] : !_isDark[i]) : false;
  }
}

bool IRSensor::calculateLinePosition(float& outPosition) const {
  uint8_t activeCount = 0;
  int8_t firstEn = -1;
  int8_t lastEn  = -1;
  bool anyAnalogLine    = false;
  bool rightAnalogNear  = false;

  for (uint8_t i = 0; i < _count; i++) {
    if (_sensorEnabled[i]) {
      if (firstEn < 0) firstEn = static_cast<int8_t>(i);
      lastEn = static_cast<int8_t>(i);
      if (_isLine[i]) {
        activeCount++;
        if (isAdcCapablePin(_pins[i])) {
          anyAnalogLine = true;
          if (i == 5) rightAnalogNear = true;
        }
      } else if (i == 5 && _calibrated && _calMax[i] > _calMin[i] && getNormalized(i) >= 180U) {
        rightAnalogNear = true;
      }
    }
  }
  if (activeCount == 0 || firstEn < 0 || lastEn < 0) {
    return false;
  }

  // Cross / horizontal bar touching both outer enabled edges (>= 5 active) -> hold straight center
  if (activeCount >= 5 && _isLine[firstEn] && _isLine[lastEn]) {
    outPosition = 0.0f;
    return true;
  }

  // Smooth analog interpolation (no +-32 jump cliffs); gate D13/D2 if line is already on IR1..IR5
  int32_t weightedSum = 0;
  uint32_t totalStrength = 0;
  for (uint8_t i = 0; i < _count; i++) {
    if (!_sensorEnabled[i]) continue;
    const bool isAdc  = isAdcCapablePin(_pins[i]);
    const bool useAdc = isAnalogOnlyPin(_pins[i]) ||
                        (_mode == SensorReadMode::ANALOG && isAdc);
    uint16_t w = 0;
    if (useAdc && _calibrated && _calMax[i] > _calMin[i]) {
      const uint16_t norm = getNormalized(i);
      if (norm >= 180U) {
        w = norm;
      }
    } else if (_isLine[i]) {
      if (isAdc || !anyAnalogLine || rightAnalogNear) {
        w = 900U;
      }
    }

    if (w > 0U) {
      weightedSum += static_cast<int32_t>(_weights[i]) * static_cast<int32_t>(w);
      totalStrength += w;
    }
  }

  if (totalStrength == 0) {
    return false;
  }

  outPosition = static_cast<float>(weightedSum) / static_cast<float>(totalStrength);
  return true;
}

void IRSensor::beginCalibration() {
  _calibrated = false;
  for (uint8_t i = 0; i < _count; i++) {
    _sensorEnabled[i] = true;
    if (isAdcCapablePin(_pins[i])) {
      _calMin[i] = 1023;
      _calMax[i] = 0;
    } else {
      // Digital pins track sawLow (_calMin -> 0) and sawHigh (_calMax -> 1)
      _calMin[i] = 1;
      _calMax[i] = 0;
    }
  }
}

void IRSensor::updateCalibration() {
  for (uint8_t i = 0; i < _count; i++) {
    const uint8_t pin = _pins[i];
    if (isAdcCapablePin(pin)) {
      const uint16_t val = static_cast<uint16_t>(analogRead(pin));
      if (val < _calMin[i]) _calMin[i] = val;
      if (val > _calMax[i]) _calMax[i] = val;
    } else {
      if (digitalRead(pin) == HIGH) {
        _calMax[i] = 1;
      } else {
        _calMin[i] = 0;
      }
    }
  }
}

void IRSensor::endCalibration(uint16_t minSpan) {
  bool anyCalibrated = false;
  for (uint8_t i = 0; i < _count; i++) {
    if (isAdcCapablePin(_pins[i]) && _calMax[i] > _calMin[i] &&
        (_calMax[i] - _calMin[i]) >= minSpan) {
      _threshold[i] = static_cast<uint16_t>((static_cast<uint32_t>(_calMin[i]) + _calMax[i]) / 2U);
      _sensorEnabled[i] = true;
      anyCalibrated = true;
    }
  }
  if (anyCalibrated) {
    for (uint8_t i = 0; i < _count; i++) {
      if (!isAdcCapablePin(_pins[i])) {
        // Mask digital pins that never toggled during calibration (e.g., D13 held LOW by LED)
        _sensorEnabled[i] = (_calMin[i] == 0 && _calMax[i] == 1);
      }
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
