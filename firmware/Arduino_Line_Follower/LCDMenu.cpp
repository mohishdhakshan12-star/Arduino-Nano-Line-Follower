#include "LCDMenu.h"
#include <EEPROM.h>
#include <Wire.h>
#include <avr/wdt.h>

// This AVR core ships Wire.setWireTimeout()/getWireTimeoutFlag() but does NOT define
// WIRE_HAS_TIMEOUT, so every "#if defined(WIRE_HAS_TIMEOUT)" guard below used to be compiled out and a
// glitched I2C bus (battery noise) could hang the whole firmware forever inside Wire.endTransmission().
// Force-enable the timeout code path.
#ifndef WIRE_HAS_TIMEOUT
#define WIRE_HAS_TIMEOUT 1
#endif

namespace {
constexpr uint8_t MAIN_ITEM_COUNT   = 7;  // Run, P, D, Speed, Motor Test, Sensor Test, Calibration
constexpr uint8_t VISIBLE_MENU_ROWS = 5;  // Rows 2..6 on 128x64 OLED
}  // namespace

LCDMenu::LCDMenu(RobotConfig& cfg, IRSensor& sensors, MotorControl& motors)
    : _cfg(cfg),
      _sensors(sensors),
      _motors(motors),
      _wireActive(false),
      _oledReady(false),
      _oledAddr(OLED_I2C_ADDRESS),
      _screen(MenuScreen::MAIN),
      _editParam(EditParam::KP),
      _mainCursor(0),
      _mainScroll(0),
      _needsRedraw(true),
      _lastLiveRefreshMs(0),
      _lastBtnSampleMs(0),
      _btnSuppressUntilMs(0),
      _lastVccRefreshMs(0),
      _lastVccMv(5000) {
  const uint8_t pins[4] = {PIN_BTN_UP, PIN_BTN_DOWN, PIN_BTN_ENTER, PIN_BTN_BACK};
  for (uint8_t i = 0; i < 4; i++) {
    _buttons[i] = {pins[i], 0, false, 0, 0, 0, false};
    _btnEvent[i] = false;
  }
}

void LCDMenu::begin() {
  for (uint8_t i = 0; i < 4; i++) {
    if (_buttons[i].pin != PIN_BTN_NONE) {
      pinMode(_buttons[i].pin, INPUT_PULLUP);
    }
  }
  delay(200);
  _lastVccMv = readNanoVccMv();
  clearButtonEventsAndLock(BTN_LOCKOUT_MS);
  if (tryInitOled()) {
    drawMainMenu();
    _needsRedraw = false;
  } else {
    _needsRedraw = true;
  }
}

// ============================================================================
// SAFE I2C & OLED INITIALIZATION (9-CLOCK BUS RECOVERY + RAM WIPE)
// ============================================================================

void LCDMenu::startWireSafe() {
  if (!_wireActive) {
    Wire.begin();
    Wire.setClock(OLED_I2C_CLOCK);
#if defined(WIRE_HAS_TIMEOUT)
    Wire.setWireTimeout(25000, true);
#endif
    _wireActive = true;
  }
}

void LCDMenu::stopWireSafe() {
  if (_wireActive) {
    Wire.end();
    _wireActive = false;
  }
}

bool LCDMenu::i2cAck(uint8_t addr) {
  if (!_wireActive) {
    pinMode(A4, INPUT_PULLUP);
    pinMode(A5, INPUT_PULLUP);
    delayMicroseconds(100);

    if (digitalRead(A4) == LOW && digitalRead(A5) == HIGH) {
      for (uint8_t clk = 0; clk < 9; clk++) {
        digitalWrite(A5, LOW);
        pinMode(A5, OUTPUT);
        delayMicroseconds(15);
        pinMode(A5, INPUT_PULLUP);
        delayMicroseconds(15);
        if (digitalRead(A4) == HIGH) break;
      }
      digitalWrite(A4, LOW);
      pinMode(A4, OUTPUT);
      delayMicroseconds(15);
      pinMode(A5, INPUT_PULLUP);
      delayMicroseconds(15);
      pinMode(A4, INPUT_PULLUP);
      delayMicroseconds(50);
    }

    if (digitalRead(A4) == LOW || digitalRead(A5) == LOW) {
      return false;
    }
    startWireSafe();
  }
  Wire.beginTransmission(addr);
  const uint8_t err = Wire.endTransmission();
#if defined(WIRE_HAS_TIMEOUT)
  if (Wire.getWireTimeoutFlag()) {
    Wire.clearWireTimeoutFlag();
    stopWireSafe();
    return false;
  }
#endif
  return (err == 0);
}

bool LCDMenu::tryInitOled() {
  uint8_t found = 0;
  const uint8_t fallbackAddr = (OLED_I2C_ADDRESS == 0x3D) ? 0x3C : 0x3D;
  if (i2cAck(OLED_I2C_ADDRESS)) {
    found = OLED_I2C_ADDRESS;
  } else if (i2cAck(fallbackAddr)) {
    found = fallbackAddr;
  }
  if (found == 0) {
    _oledReady = false;
    return false;
  }

  delay(150);
  if (!i2cAck(found)) {
    _oledReady = false;
    return false;
  }

  _oledAddr = found;
#if OLED_USE_SH1106
  _oled.begin(&SH1106_128x64, _oledAddr);
#else
  _oled.begin(&Adafruit128x64, _oledAddr);
#endif

  _oled.ssd1306WriteCmd(0x20);
  _oled.ssd1306WriteCmd(0x02);
  _oled.ssd1306WriteCmd(0xA4);
  _oled.ssd1306WriteCmd(0xA6);
  _oled.setFont(System5x7);
  _oled.setContrast(OLED_CONTRAST);

  for (uint8_t page = 0; page < 8; page++) {
    _oled.ssd1306WriteCmd(static_cast<uint8_t>(0xB0 | page));
    _oled.ssd1306WriteCmd(0x00);
    _oled.ssd1306WriteCmd(0x10);
    for (uint8_t col = 0; col < 132; col++) {
      _oled.ssd1306WriteRamBuf(0x00);
    }
  }
  _oled.ssd1306WriteCmd(0xAF);
  _oled.clear();

#if defined(WIRE_HAS_TIMEOUT)
  if (Wire.getWireTimeoutFlag()) {
    Wire.clearWireTimeoutFlag();
    stopWireSafe();
    _oledReady = false;
    return false;
  }
#endif

  _oledReady   = true;
  _needsRedraw = true;
  Serial.print(F("[OLED] Initialized cleanly at 0x"));
  Serial.println(_oledAddr, HEX);
  return true;
}

void LCDMenu::checkOledConnection() {
  if (!_oledReady) {
    tryInitOled();
  }
}

void LCDMenu::handleWireRecovery() {
#if defined(WIRE_HAS_TIMEOUT)
  if (Wire.getWireTimeoutFlag()) {
    Wire.clearWireTimeoutFlag();
    stopWireSafe();
    _oledReady   = false;
    _needsRedraw = true;
  }
#endif
}

void LCDMenu::printOledRow(uint8_t row, const char* text) {
  if (!_oledReady || row >= 8) return;
  _oled.setCursor(0, row);
  _oled.print(text);
  _oled.clearToEOL();
  handleWireRecovery();
}

void LCDMenu::printOledRowP(uint8_t row, const __FlashStringHelper* text) {
  if (!_oledReady || row >= 8) return;
  _oled.setCursor(0, row);
  _oled.print(text);
  _oled.clearToEOL();
  handleWireRecovery();
}

void LCDMenu::showToast(const __FlashStringHelper* line1,
                        const __FlashStringHelper* line2,
                        uint16_t durationMs) {
  if (!_oledReady) return;
  _oled.clear();
  printOledRowP(3, line1);
  printOledRowP(5, line2);
  for (uint32_t t0 = millis(); (millis() - t0) < durationMs;) {
    wdt_reset();
    delay(10);
  }
  _oled.clear();
  clearButtonEventsAndLock(BTN_LOCKOUT_MS);
  _needsRedraw = true;
}

uint16_t LCDMenu::readNanoVccMv() {
#if defined(__AVR_ATmega328P__) || defined(__AVR_ATmega328__) || defined(__AVR_ATmega168__)
  const uint8_t prevAdmux = ADMUX;
  ADMUX = _BV(REFS0) | _BV(MUX3) | _BV(MUX2) | _BV(MUX1);
  delayMicroseconds(1500);
  // First conversion after switching to 1.1V bandgap can carry residual charge
  ADCSRA |= _BV(ADSC);
  while (bit_is_set(ADCSRA, ADSC)) {}
  ADCSRA |= _BV(ADSC);
  while (bit_is_set(ADCSRA, ADSC)) {}
  const uint16_t adc = ADC;
  // Restore AVCC reference and clear multiplexer so IR analogRead() stays accurate
  ADMUX = (prevAdmux & ~0x1FU) | _BV(REFS0);
  delayMicroseconds(200);
  return (adc > 0) ? static_cast<uint16_t>(1125300UL / adc) : 0;
#else
  return 5000;
#endif
}

// ============================================================================
// NON-BLOCKING SPIKE-TOLERANT DEBOUNCER (NO EXTRA/DOUBLE TRIGGERS)
// ============================================================================

// Majority-vote read: 5 quick samples 25 us apart; LOW only if >= BTN_VOTE_LOW_MIN are LOW.
// Rejects short EMI / buck-converter ground-bounce glitches on the button line.
static bool readButtonLow(uint8_t pin) {
  uint8_t lows = 0;
  for (uint8_t k = 0; k < BTN_VOTE_SAMPLES; k++) {
    if (digitalRead(pin) == LOW) lows++;
    if (k + 1 < BTN_VOTE_SAMPLES) delayMicroseconds(25);
  }
  return lows >= BTN_VOTE_LOW_MIN;
}

void LCDMenu::clearButtonEventsAndLock(uint16_t lockoutMs) {
  const uint32_t now = millis();
  _btnSuppressUntilMs = now + lockoutMs;
  for (uint8_t i = 0; i < 4; i++) {
    _btnEvent[i] = false;
    ButtonState& b = _buttons[i];
    b.lastPressMs  = now;
    b.lastRepeatMs = now;
    b.repeatOk     = false;
    const bool low = (b.pin != PIN_BTN_NONE) && readButtonLow(b.pin);
    b.lowScore       = low ? BTN_INTEGRATOR_MAX : 0;
    b.waitingRelease = low;  // "latched pressed" state; must fully release before next event
  }
}

// Symmetric integrator debouncer:
//   - every BTN_SAMPLE_MS the (majority-voted) pin level moves a per-button counter +1 (LOW) / -1 (HIGH)
//   - counter reaches BTN_INTEGRATOR_MAX  -> button is PRESSED  (one event)
//   - counter falls back to 0              -> button is RELEASED (re-armed)
// Sparse noise spikes can only nudge the counter by +-1 and are cancelled by the next sample, so they
// can neither create a press nor keep a released button "latched" (the cause of dead buttons).
void LCDMenu::pollButtons() {
  const uint32_t now = millis();
  if ((now - _lastBtnSampleMs) < BTN_SAMPLE_MS) {
    for (uint8_t i = 0; i < 4; i++) {
      _btnEvent[i] = false;
    }
    return;
  }
  _lastBtnSampleMs = now;

  const bool suppressed  = (static_cast<int32_t>(_btnSuppressUntilMs - now) > 0);
  const bool allowRepeat = (_screen == MenuScreen::EDIT_VALUE) && !suppressed;

  for (uint8_t i = 0; i < 4; i++) {
    _btnEvent[i] = false;
    ButtonState& b = _buttons[i];
    if (b.pin == PIN_BTN_NONE) continue;

    if (readButtonLow(b.pin)) {
      if (b.lowScore < BTN_INTEGRATOR_MAX) b.lowScore++;
    } else {
      if (b.lowScore > 0) b.lowScore--;
    }

    if (!b.waitingRelease) {
      if (b.lowScore >= BTN_INTEGRATOR_MAX) {
        b.waitingRelease = true;
        if (!suppressed && (now - b.lastPressMs) >= BTN_LOCKOUT_MS) {
          b.lastPressMs  = now;
          b.lastRepeatMs = now;
          b.repeatOk     = true;
          _btnEvent[i]   = true;
          Serial.print(F("[BTN] Pin D"));
          Serial.println(b.pin);
        } else {
          b.repeatOk = false;  // press swallowed (lockout / screen transition)
        }
      }
    } else {
      if (b.lowScore == 0) {
        b.waitingRelease = false;
        b.repeatOk       = false;
      } else if (allowRepeat && b.repeatOk &&
                 b.lowScore >= (BTN_INTEGRATOR_MAX - 1) &&
                 (i == static_cast<uint8_t>(ButtonId::UP) ||
                  i == static_cast<uint8_t>(ButtonId::DOWN) ||
                  i == static_cast<uint8_t>(ButtonId::ENTER))) {
        if ((now - b.lastPressMs) >= BTN_REPEAT_DELAY_MS &&
            (now - b.lastRepeatMs) >= BTN_REPEAT_PERIOD_MS) {
          b.lastRepeatMs = now;
          _btnEvent[i]   = true;
        }
      }
    }
  }
}

// ============================================================================
// MENU STATE MACHINE
// ============================================================================

RobotMode LCDMenu::update(RobotMode currentMode, float lastError, bool lineFound) {
  pollButtons();

  if (!_oledReady && currentMode != RobotMode::RUNNING &&
      currentMode != RobotMode::CALIBRATING && currentMode != RobotMode::MOTOR_TEST) {
    if (millis() - _lastLiveRefreshMs >= 1000) {
      _lastLiveRefreshMs = millis();
      checkOledConnection();
    }
  }

  switch (currentMode) {
    case RobotMode::RUNNING:
      if (pressed(ButtonId::BACK)) {
        _motors.stopAndStandby();
        _screen      = MenuScreen::MAIN;
        _needsRedraw = true;
        if (_oledReady) _oled.clear();
        clearButtonEventsAndLock(BTN_LOCKOUT_MS);
        return RobotMode::MENU;
      }
      return RobotMode::RUNNING;

    case RobotMode::LINE_LOST:
    case RobotMode::POWER_FAULT:
      if (pressed(ButtonId::BACK) || pressed(ButtonId::ENTER) || pressed(ButtonId::DOWN)) {
        _motors.stopAndStandby();
        _screen      = MenuScreen::MAIN;
        _needsRedraw = true;
        if (_oledReady) _oled.clear();
        clearButtonEventsAndLock(BTN_LOCKOUT_MS);
        return RobotMode::MENU;
      }
      return currentMode;

    case RobotMode::SENSOR_TEST:
      if (pressed(ButtonId::BACK)) {
        _screen      = MenuScreen::MAIN;
        _needsRedraw = true;
        if (_oledReady) _oled.clear();
        clearButtonEventsAndLock(BTN_LOCKOUT_MS);
        return RobotMode::MENU;
      }
      if (_needsRedraw || (millis() - _lastLiveRefreshMs >= 80)) {
        _lastLiveRefreshMs = millis();
        drawSensorTestScreen();
        _needsRedraw = false;
      }
      (void)lastError;
      (void)lineFound;
      return RobotMode::SENSOR_TEST;

    case RobotMode::MOTOR_TEST:
    case RobotMode::CALIBRATING:
      return currentMode;

    case RobotMode::MENU:
    default: {
      RobotMode nextMode = RobotMode::MENU;
      if (_screen == MenuScreen::MAIN) {
        handleMainMenu(nextMode);
      } else {
        handleEditScreen();
      }
      if (nextMode == RobotMode::MENU && _needsRedraw) {
        if (_screen == MenuScreen::MAIN) {
          drawMainMenu();
        } else {
          drawEditScreen();
        }
        _needsRedraw = false;
      } else if (nextMode == RobotMode::MENU && _screen == MenuScreen::MAIN && _oledReady &&
                 (millis() - _lastLiveRefreshMs >= 200)) {
        const uint32_t now = millis();
        _lastLiveRefreshMs = now;
        if (now - _lastVccRefreshMs >= 1000UL) {
          _lastVccRefreshMs = now;
          const uint16_t prevTenths = _lastVccMv / 100U;
          _lastVccMv = readNanoVccMv();
          if ((_lastVccMv / 100U) != prevTenths) {
            drawMainHeaderRow();  // Redraw only when the displayed value changes
          }
        }
        char statusRow[22];
        static char lastStatusRow[22] = "";
        const bool beat = ((now / 400UL) & 1UL) != 0;
        snprintf_P(statusRow, sizeof(statusRow), PSTR("3:%c 11:%c 12:%c      %c"),
                   digitalRead(PIN_BTN_DOWN) == LOW ? 'L' : 'H',
                   digitalRead(PIN_BTN_ENTER) == LOW ? 'L' : 'H',
                   digitalRead(PIN_BTN_BACK) == LOW ? 'L' : 'H',
                   beat ? '*' : ' ');
        if (strcmp(statusRow, lastStatusRow) != 0) {  // Skip I2C traffic when nothing changed
          strcpy(lastStatusRow, statusRow);
          printOledRow(1, statusRow);
        }
      }
      return nextMode;
    }
  }
}

void LCDMenu::handleMainMenu(RobotMode& mode) {
  if (pressed(ButtonId::UP)) {
    _mainCursor = (_mainCursor == 0) ? (MAIN_ITEM_COUNT - 1) : (_mainCursor - 1);
    _needsRedraw = true;
  }
  if (pressed(ButtonId::DOWN)) {
    _mainCursor = (_mainCursor + 1) % MAIN_ITEM_COUNT;
    _needsRedraw = true;
  }

  if (_mainCursor < _mainScroll) _mainScroll = _mainCursor;
  if (_mainCursor >= _mainScroll + VISIBLE_MENU_ROWS) {
    _mainScroll = _mainCursor - VISIBLE_MENU_ROWS + 1;
  }

  if (pressed(ButtonId::ENTER)) {
    _needsRedraw = true;
    if (_oledReady) _oled.clear();

    switch (_mainCursor) {
      case 0:  // 1. Run Robot
        if (_sensors.isCalibrated()) {
          mode = RobotMode::RUNNING;
        } else {
          Serial.println(F("[RUN] Blocked: Calibrate first!"));
          showToast(F("  CALIBRATE FIRST!"), F(" Run 7.Calibration"), 1200);
        }
        break;

      case 1:  // 2. P Value
        openEditor(EditParam::KP);
        break;

      case 2:  // 3. D Value
        openEditor(EditParam::KD);
        break;

      case 3:  // 4. Speed
        openEditor(EditParam::BASE_SPEED);
        break;

      case 4:  // 5. Motor Test (2s Fwd -> 2s Back -> 2s Left -> 2s Right)
        mode = RobotMode::MOTOR_TEST;
        break;

      case 5:  // 6. Sensor Test
        mode = RobotMode::SENSOR_TEST;
        break;

      case 6:  // 7. Calibration (Direct full-left spin, RAM-only)
        mode = RobotMode::CALIBRATING;
        break;
    }
  }
}

void LCDMenu::openEditor(EditParam param) {
  _editParam   = param;
  _screen      = MenuScreen::EDIT_VALUE;
  _needsRedraw = true;
  if (_oledReady) _oled.clear();
  clearButtonEventsAndLock(BTN_LOCKOUT_MS);
}

void LCDMenu::handleEditScreen() {
  if (pressed(ButtonId::DOWN)) {
    stepEditedValue(-1);
    _needsRedraw = true;
  }
  if (pressed(ButtonId::UP) || pressed(ButtonId::ENTER)) {
    stepEditedValue(+1);
    _needsRedraw = true;
  }
  if (pressed(ButtonId::BACK)) {
    if (_cfg.baseSpeed > _cfg.maxSpeed) {
      _cfg.maxSpeed = _cfg.baseSpeed;
    }
    saveConfigToEEPROM(_cfg);
    _screen      = MenuScreen::MAIN;
    _needsRedraw = true;
    if (_oledReady) _oled.clear();
    clearButtonEventsAndLock(BTN_LOCKOUT_MS);
  }
}

void LCDMenu::stepEditedValue(int8_t dir) {
  switch (_editParam) {
    case EditParam::KP:
      _cfg.kp = constrain(_cfg.kp + (0.5f * dir), 0.0f, 50.0f);
      break;
    case EditParam::KD:
      _cfg.kd = constrain(_cfg.kd + (1.0f * dir), 0.0f, 100.0f);
      break;
    case EditParam::BASE_SPEED: {
      int16_t v = static_cast<int16_t>(_cfg.baseSpeed) + (5 * dir);
      _cfg.baseSpeed = static_cast<uint8_t>(constrain(v, 0, 255));
      break;
    }
  }
}

// ============================================================================
// OLED SCREEN DRAWING
// ============================================================================

void LCDMenu::drawMainHeaderRow() {
  if (!_oledReady) return;
  char header[22];
  const char* tag = "";
  if (_lastVccMv > 0 && _lastVccMv < PWR_WARN_LOW_MV) {
    tag = "!";
  } else if (_lastVccMv > PWR_WARN_HIGH_MV) {
    tag = "^";
  }
  snprintf_P(header, sizeof(header), PSTR("LINE FOLLOWER %s%u.%uV"),
             tag, _lastVccMv / 1000U, (_lastVccMv % 1000U) / 100U);
  printOledRow(0, header);
}

void LCDMenu::drawMainMenu() {
  if (!_oledReady) return;

  _lastVccMv        = readNanoVccMv();
  _lastVccRefreshMs = millis();
  drawMainHeaderRow();

  char statusRow[22];
  snprintf_P(statusRow, sizeof(statusRow), PSTR("3:%c 11:%c 12:%c      *"),
             digitalRead(PIN_BTN_DOWN) == LOW ? 'L' : 'H',
             digitalRead(PIN_BTN_ENTER) == LOW ? 'L' : 'H',
             digitalRead(PIN_BTN_BACK) == LOW ? 'L' : 'H');
  printOledRow(1, statusRow);

  char line[22];
  char valBuf[8];

  for (uint8_t slot = 0; slot < VISIBLE_MENU_ROWS; slot++) {
    const uint8_t idx = _mainScroll + slot;
    const uint8_t row = 2 + slot;
    if (idx >= MAIN_ITEM_COUNT) {
      printOledRow(row, "");
      continue;
    }

    const char mark = (idx == _mainCursor) ? '>' : ' ';
    switch (idx) {
      case 0:
        snprintf_P(line, sizeof(line), PSTR("%c1. Run Robot [%S]"),
                   mark, _sensors.isCalibrated() ? PSTR("RDY") : PSTR("CAL"));
        break;
      case 1:
        formatFixed1(valBuf, sizeof(valBuf), _cfg.kp);
        snprintf_P(line, sizeof(line), PSTR("%c2. P Value : %5s"), mark, valBuf);
        break;
      case 2:
        formatFixed1(valBuf, sizeof(valBuf), _cfg.kd);
        snprintf_P(line, sizeof(line), PSTR("%c3. D Value : %5s"), mark, valBuf);
        break;
      case 3:
        snprintf_P(line, sizeof(line), PSTR("%c4. Speed   :   %3u"), mark, _cfg.baseSpeed);
        break;
      case 4:
        snprintf_P(line, sizeof(line), PSTR("%c5. Motor Test"), mark);
        break;
      case 5:
        snprintf_P(line, sizeof(line), PSTR("%c6. Sensor Test"), mark);
        break;
      case 6:
        snprintf_P(line, sizeof(line), PSTR("%c7. Calibration"), mark);
        break;
    }
    printOledRow(row, line);
  }

  printOledRowP(7, F("D3:v  D11:OK  D12:<<"));
}

void LCDMenu::drawEditScreen() {
  if (!_oledReady) return;
  printOledRowP(0, F("     EDIT VALUE"));
  printOledRowP(1, F("---------------------"));

  char valBuf[12];
  const __FlashStringHelper* title = F("");

  switch (_editParam) {
    case EditParam::KP:
      title = F("P Gain (Kp) [0..50]");
      formatFixed1(valBuf, sizeof(valBuf), _cfg.kp);
      break;
    case EditParam::KD:
      title = F("D Gain (Kd) [0..100]");
      formatFixed1(valBuf, sizeof(valBuf), _cfg.kd);
      break;
    case EditParam::BASE_SPEED:
      title = F("Base Speed [0..255]");
      snprintf_P(valBuf, sizeof(valBuf), PSTR("%u"), _cfg.baseSpeed);
      break;
  }

  printOledRowP(2, title);
  printOledRow(3, "");

  char paddedVal[10];
  snprintf_P(paddedVal, sizeof(paddedVal), PSTR("%-8s"), valBuf);
  _oled.set2X();
  _oled.setCursor(18, 4);
  _oled.print(paddedVal);
  _oled.set1X();

  printOledRowP(7, F("D3:-  D11:+   D12:OK"));
}

void LCDMenu::drawSensorTestScreen() {
  if (!_oledReady) return;
  _sensors.readAll();

  char numRow[22];
  char barRow[22];
  numRow[0] = ' '; numRow[1] = ' '; numRow[2] = '[';
  barRow[0] = ' '; barRow[1] = ' '; barRow[2] = '[';
  uint8_t idx = 3;
  for (uint8_t i = 0; i < NUM_IR_SENSORS; i++) {
    const bool det = _sensors.isLineDetected(i);
    numRow[idx] = det ? '1' : '0';
    barRow[idx] = det ? '#' : '.';
    idx++;
    if (i < NUM_IR_SENSORS - 1) {
      numRow[idx] = ' ';
      barRow[idx] = ' ';
      idx++;
    }
  }
  numRow[idx] = ']'; barRow[idx] = ']';
  numRow[idx + 1] = '\0'; barRow[idx + 1] = '\0';

  float pos = 0.0f;
  const bool found = _sensors.calculateLinePosition(pos);
  char posBuf[8];
  if (found) {
    formatFixed1(posBuf, sizeof(posBuf), pos);
  } else {
    strcpy_P(posBuf, PSTR("LOST"));
  }

  char metaLine[22];
  snprintf_P(metaLine, sizeof(metaLine), PSTR("%S Pos:%5s Act:%u"),
             _sensors.isTrackingBlackLine() ? PSTR("BLK") : PSTR("WHT"),
             posBuf, _sensors.getActiveCount());

  char rawLine[22];
  snprintf_P(rawLine, sizeof(rawLine), PSTR("6:%3u 7:%3u 13:%c 2:%c"),
             min(_sensors.getRawValue(4), 999U),
             min(_sensors.getRawValue(5), 999U),
             _sensors.isRawHigh(6) ? 'H' : 'L',
             _sensors.isRawHigh(7) ? 'H' : 'L');

  printOledRowP(0, F("     SENSOR TEST"));
  printOledRow(1, rawLine);
  printOledRowP(2, F("L  1 2 3 4 5 6 7 8  R"));
  printOledRow(3, numRow);
  printOledRow(4, barRow);
  printOledRow(5, metaLine);
  printOledRowP(6, _sensors.isCalibrated() ? F("Cal: YES (RAM)") : F("Cal: NO (Default)"));
  printOledRowP(7, F("D12:BACK TO MENU"));
}

void LCDMenu::drawMotorTestProgress(uint8_t stepIndex, uint8_t secondsLeft) {
  if (!_oledReady) return;

  static const char s0[] PROGMEM = "1/4: BOTH FORWARD";
  static const char s1[] PROGMEM = "2/4: BOTH BACKWARD";
  static const char s2[] PROGMEM = "3/4: LEFT MOTOR";
  static const char s3[] PROGMEM = "4/4: RIGHT MOTOR";
  static const char* const stepNames[4] PROGMEM = {s0, s1, s2, s3};

  printOledRowP(0, F("     MOTOR TEST"));
  printOledRowP(1, F("---------------------"));

  char line[22];
  if (stepIndex < 4) {
    PGM_P lbl = reinterpret_cast<PGM_P>(pgm_read_ptr(&stepNames[stepIndex]));
    snprintf_P(line, sizeof(line), PSTR("%S"), lbl);
    printOledRow(3, line);
  }
  snprintf_P(line, sizeof(line), PSTR("PWM:%u  Time:%us"), MOTOR_TEST_PWM, secondsLeft);
  printOledRow(5, line);
  printOledRowP(7, F("D12: STOP & EXIT"));
}

void LCDMenu::drawCalibrationProgress(uint8_t secondsLeft) {
  if (!_oledReady) return;
  char line[22];
  printOledRowP(0, F("   CALIBRATING IR"));
  printOledRowP(2, F("Rotating FULL LEFT..."));
  snprintf_P(line, sizeof(line), PSTR("Time left: %us"), secondsLeft);
  printOledRow(4, line);
  printOledRowP(6, F("RAM only (erases off)"));
  printOledRowP(7, F("D12: CANCEL"));
}

void LCDMenu::drawRunningScreen(float error, bool lineFound, int16_t leftSpd, int16_t rightSpd) {
  (void)error;
  (void)lineFound;
  (void)leftSpd;
  (void)rightSpd;
  if (!_oledReady) return;

  char line[22];
  char pBuf[8];
  char dBuf[8];
  formatFixed1(pBuf, sizeof(pBuf), _cfg.kp);
  formatFixed1(dBuf, sizeof(dBuf), _cfg.kd);

  _oled.clear();
  printOledRowP(0, F("   LINE FOLLOWER"));
  printOledRowP(2, F("  PID RUNNING (125Hz)"));
  snprintf_P(line, sizeof(line), PSTR("P:%s D:%s S:%u"), pBuf, dBuf, _cfg.baseSpeed);
  printOledRow(4, line);
  printOledRowP(7, F("PRESS D12 TO STOP"));
}

void LCDMenu::drawLineLostScreen() {
  if (!_oledReady) return;
  _oled.clear();
  printOledRowP(2, F("    LINE LOST!"));
  printOledRowP(4, F(" Motors Stopped Safe"));
  printOledRowP(5, F("    (STBY = LOW)"));
  printOledRowP(7, F("Press any key -> MENU"));
}

void LCDMenu::drawPowerFaultScreen(uint16_t vccMv) {
  if (!_oledReady) return;
  _oled.clear();
  printOledRowP(1, F("   LOW POWER RAIL!"));
  char line[22];
  snprintf_P(line, sizeof(line), PSTR(" 5V Rail = %u.%02uV"),
             vccMv / 1000U, (vccMv % 1000U) / 10U);
  printOledRow(3, line);
  printOledRowP(4, F(" Motors Stopped Safe"));
  printOledRowP(5, F(" Check Buck / Batt"));
  printOledRowP(7, F("Press any key -> MENU"));
}

// ============================================================================
// FORMATTING & EEPROM PERSISTENCE
// ============================================================================

void LCDMenu::formatFixed1(char* out, size_t len, float val) {
  const int32_t tenths = static_cast<int32_t>(val >= 0.0f ? (val * 10.0f + 0.5f)
                                                          : (val * 10.0f - 0.5f));
  const int32_t absT = (tenths < 0) ? -tenths : tenths;
  snprintf_P(out, len, PSTR("%S%ld.%ld"), (tenths < 0) ? PSTR("-") : PSTR(""),
             static_cast<long>(absT / 10), static_cast<long>(absT % 10));
}

uint8_t LCDMenu::computeChecksum(const RobotConfig& cfg) {
  const uint8_t* bytes = reinterpret_cast<const uint8_t*>(&cfg);
  const size_t len = sizeof(RobotConfig) - sizeof(cfg.checksum);
  uint8_t sum = 0x5A;
  for (size_t i = 0; i < len; i++) {
    sum ^= bytes[i];
    sum = static_cast<uint8_t>((sum << 1) | (sum >> 7));
  }
  return sum;
}

void LCDMenu::loadDefaultConfig(RobotConfig& cfg) {
  cfg.magic             = EEPROM_CONFIG_MAGIC;
  cfg.version           = EEPROM_CONFIG_VERSION;
  cfg.kp                = DEFAULT_KP;
  cfg.ki                = DEFAULT_KI;
  cfg.kd                = DEFAULT_KD;
  cfg.baseSpeed         = DEFAULT_BASE_SPEED;
  cfg.maxSpeed          = DEFAULT_MAX_SPEED;
  cfg.minSpeed          = DEFAULT_MIN_SPEED;
  cfg.invertLeft        = DEFAULT_LEFT_INVERTED;
  cfg.invertRight       = DEFAULT_RIGHT_INVERTED;
  cfg.swapChannels      = DEFAULT_SWAP_CHANNELS;
  cfg.activeHighOnDark  = DEFAULT_ACTIVE_HIGH_DARK;
  cfg.useAnalogRead     = DEFAULT_USE_ANALOG_IR;
  cfg.lineLossTimeoutMs = DEFAULT_LINE_LOSS_MS;
  cfg.checksum          = computeChecksum(cfg);
}

bool LCDMenu::loadConfigFromEEPROM(RobotConfig& cfg) {
  RobotConfig stored;
  EEPROM.get(0, stored);
  if (stored.magic == EEPROM_CONFIG_MAGIC &&
      stored.version == EEPROM_CONFIG_VERSION &&
      stored.checksum == computeChecksum(stored)) {
    cfg = stored;
    return true;
  }
  loadDefaultConfig(cfg);
  saveConfigToEEPROM(cfg);
  return false;
}

void LCDMenu::saveConfigToEEPROM(const RobotConfig& cfg) {
  RobotConfig copy = cfg;
  copy.magic    = EEPROM_CONFIG_MAGIC;
  copy.version  = EEPROM_CONFIG_VERSION;
  copy.checksum = computeChecksum(copy);
  EEPROM.put(0, copy);
}
