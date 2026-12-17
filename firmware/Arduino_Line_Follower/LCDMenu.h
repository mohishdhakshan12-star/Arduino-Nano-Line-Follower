#ifndef LCD_MENU_H
#define LCD_MENU_H

#include <Arduino.h>
#include <SSD1306Ascii.h>
#include <SSD1306AsciiWire.h>
#include "Configuration.h"
#include "IRSensor.h"
#include "MotorControl.h"

// Top-level operating modes driven by the catalog state machine
enum class RobotMode : uint8_t {
  MENU = 0,
  MOTOR_TEST,
  SENSOR_TEST,
  CALIBRATING,
  RUNNING,
  LINE_LOST,
  POWER_FAULT
};

enum class ButtonId : uint8_t {
  UP = 0,
  DOWN,
  ENTER,
  BACK
};

class LCDMenu {
 public:
  LCDMenu(RobotConfig& cfg, IRSensor& sensors, MotorControl& motors);

  void begin();

  RobotMode update(RobotMode currentMode, float lastError, bool lineFound);

  // Active mode screen renderers
  void drawRunningScreen(float error, bool lineFound, int16_t leftSpd, int16_t rightSpd);
  void drawLineLostScreen();
  void drawPowerFaultScreen(uint16_t vccMv);
  void drawCalibrationProgress(uint8_t secondsLeft);
  void drawMotorTestProgress(uint8_t stepIndex, uint8_t secondsLeft);
  void showToast(const __FlashStringHelper* line1,
                 const __FlashStringHelper* line2,
                 uint16_t durationMs = 900);

  void invalidate() { _needsRedraw = true; }
  void clearButtonEventsAndLock(uint16_t lockoutMs = BTN_LOCKOUT_MS);

  // Clean AVCC rail measurement (restores ADMUX to AVCC reference afterwards)
  static uint16_t readNanoVccMv();

  // EEPROM helpers (stores Kp, Kd, Speed; calibration is RAM-only!)
  static void loadDefaultConfig(RobotConfig& cfg);
  static bool loadConfigFromEEPROM(RobotConfig& cfg);
  static void saveConfigToEEPROM(const RobotConfig& cfg);

  bool wasBackPressed() const { return _btnEvent[static_cast<uint8_t>(ButtonId::BACK)]; }
  bool isOledReady() const { return _oledReady; }

 private:
  enum class MenuScreen : uint8_t {
    MAIN = 0,
    EDIT_VALUE
  };

  enum class EditParam : uint8_t {
    KP = 0,
    KD,
    BASE_SPEED
  };

  struct ButtonState {
    uint8_t  pin;
    uint8_t  lowScore;
    bool     waitingRelease;
    uint32_t lastPressMs;
    uint32_t lastLowSeenMs;
    uint32_t lastRepeatMs;
    bool     repeatOk;
  };

  RobotConfig&     _cfg;
  IRSensor&        _sensors;
  MotorControl&    _motors;
  SSD1306AsciiWire _oled;

  bool       _wireActive;
  bool       _oledReady;
  uint8_t    _oledAddr;

  MenuScreen _screen;
  EditParam  _editParam;
  uint8_t    _mainCursor;
  uint8_t    _mainScroll;
  bool       _needsRedraw;
  uint32_t   _lastLiveRefreshMs;
  uint32_t   _lastBtnSampleMs;
  uint32_t   _btnSuppressUntilMs;
  uint32_t   _lastVccRefreshMs;
  uint16_t   _lastVccMv;

  ButtonState _buttons[4];
  bool        _btnEvent[4];

  // I2C & OLED safe helpers
  void startWireSafe();
  void stopWireSafe();
  bool i2cAck(uint8_t addr);
  bool tryInitOled();
  void checkOledConnection();
  void handleWireRecovery();
  void printOledRow(uint8_t row, const char* text);
  void printOledRowP(uint8_t row, const __FlashStringHelper* text);
  void drawMainHeaderRow();

  // Input polling
  void pollButtons();
  bool pressed(ButtonId id) const { return _btnEvent[static_cast<uint8_t>(id)]; }

  // Menu navigation
  void handleMainMenu(RobotMode& mode);
  void handleEditScreen();
  void openEditor(EditParam param);
  void stepEditedValue(int8_t dir);

  // Drawing functions
  void drawMainMenu();
  void drawEditScreen();
  void drawSensorTestScreen();

  static void formatFixed1(char* out, size_t len, float val);
  static uint8_t computeChecksum(const RobotConfig& cfg);
};

#endif  // LCD_MENU_H
