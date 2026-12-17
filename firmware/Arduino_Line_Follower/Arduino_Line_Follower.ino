/*
 * ============================================================================
 * STAGE 3 & 4 INTEGRATED FIRMWARE: OLED CATALOG + 8-IR PID LINE FOLLOWER
 * ============================================================================
 * Hardware Summary (Arduino Nano ATmega328P - 16 MHz):
 *   TB6612FNG : PWMA=D5, AIN1=D7, AIN2=D8, PWMB=D6, BIN1=D9, BIN2=D10, STBY=D4
 *               (Left motor inverted = true; Right motor inverted = false)
 *   OLED 0x3C : SDA=A4, SCL=A5 (GM009605v4.3 / SSD1306 128x64 I2C)
 *   Buttons   : DOWN=D3, ENTER=D11, BACK=D12 (INPUT_PULLUP, active LOW)
 *   8 IR Pins : A0, A1, A2, A3, A6, A7, D13, D2 (Leftmost IR1 -> Rightmost IR8)
 *
 * Catalog Items:
 *   1. Run Robot   -> Runs directly if calibrated in this session; else prompts
 *                     "CALIBRATE FIRST!"
 *   2. P Value     -> Adjust Kp (saved in EEPROM)
 *   3. D Value     -> Adjust Kd (saved in EEPROM)
 *   4. Speed       -> Adjust Base Speed (saved in EEPROM)
 *   5. Motor Test  -> Automatic 2s Both Fwd -> 2s Both Back -> 2s Left -> 2s Right
 *   6. Sensor Test -> Live 8-IR readout (auto-detects Black-on-White & White-on-Black)
 *   7. Calibration -> Full-left spin calibration (stored in RAM; erased on power off)
 * ============================================================================
 */

#include <Arduino.h>
#include <avr/wdt.h>
#include "Configuration.h"
#include "MotorControl.h"
#include "IRSensor.h"
#include "PIDController.h"
#include "LCDMenu.h"

static RobotConfig config;

static MotorControl motors(
    PIN_MOTOR_PWMA, PIN_MOTOR_AIN1, PIN_MOTOR_AIN2,
    PIN_MOTOR_PWMB, PIN_MOTOR_BIN1, PIN_MOTOR_BIN2,
    PIN_MOTOR_STBY);

static IRSensor irSensors(IR_SENSOR_PINS, IR_SENSOR_WEIGHTS, NUM_IR_SENSORS);
static PIDController pid(DEFAULT_KP, DEFAULT_KI, DEFAULT_KD);
static LCDMenu menu(config, irSensors, motors);

static RobotMode currentMode       = RobotMode::MENU;
static RobotMode previousMode      = RobotMode::MENU;

// Line following runtime state
static float    lastError          = 0.0f;
static float    lastSteerError     = 0.0f;
static bool     lastLineFound      = false;
static bool     lastTrackBlackLine = DEFAULT_TRACK_BLACK_LINE;
static bool     lineLostActive     = false;
static uint32_t lineLostStartMs    = 0;
static uint32_t allActiveStartMs   = 0;
static uint8_t  edgeHoldCount      = 0;
static uint32_t lastPidMs          = 0;
static uint32_t lastRunOledMs      = 0;
static int16_t  lastLeftSpd        = 0;
static int16_t  lastRightSpd       = 0;

// Corner brake state and "which side did the line last leave on" latch (-1 left, +1 right, 0 unknown)
static int8_t   lastSide           = 0;
static uint32_t turnExitMs         = 0;
static int8_t   cornerDirSeen      = 0;
static uint8_t  cornerVotes        = 0;

// Straight-line boost state
static uint32_t straightStartMs    = 0;   // When the line first became "centered" (0 = not centered)
static int16_t  boostExtra         = 0;   // PWM currently added on top of the cruise speed

static void resetBoost() {
  straightStartMs = 0;
  boostExtra      = 0;
}

// Non-blocking calibration state (RAM-only: lost on power disconnect)
static uint32_t calStartMs         = 0;
static uint8_t  calLastSecShown    = 255;

// Non-blocking 4-step automatic Motor Test state
static uint8_t  motorStepIndex     = 0;
static bool     motorInPause       = false;
static uint32_t motorStepStartMs   = 0;
static uint8_t  motorLastSecShown  = 255;

// Power-rail health tracking while motors are active
static uint32_t lastMotorRampMs    = 0;
static uint32_t lastPwrCheckMs     = 0;
static uint8_t  lowPwrStreak       = 0;

static void syncSubsystemsWithConfig() {
  motors.setDirectionConfig(config.invertLeft, config.invertRight, config.swapChannels);
  irSensors.setReadMode(config.useAnalogRead ? SensorReadMode::ANALOG : SensorReadMode::DIGITAL);
  irSensors.setActiveHighOnDark(config.activeHighOnDark);
#if LINE_COLOR_MODE == 0
  irSensors.setAutoLineColor(true);  // Handle both Black-on-White and White-on-Black
#else
  irSensors.setAutoLineColor(false);
  irSensors.setTrackBlackLine(LINE_COLOR_MODE == 1);  // 1 = black line, 2 = white line
#endif
  pid.setGains(config.kp, config.ki, config.kd);
}

static void getMotorTestTargets(uint8_t step, int16_t& outLeft, int16_t& outRight) {
  switch (step) {
    case 0:
      outLeft  = MOTOR_TEST_PWM;
      outRight = MOTOR_TEST_PWM;
      break;
    case 1:
      outLeft  = -static_cast<int16_t>(MOTOR_TEST_PWM);
      outRight = -static_cast<int16_t>(MOTOR_TEST_PWM);
      break;
    case 2:
      outLeft  = MOTOR_TEST_PWM;
      outRight = 0;
      break;
    case 3:
    default:
      outLeft  = 0;
      outRight = MOTOR_TEST_PWM;
      break;
  }
}

static void logMotorTestStep(uint8_t step) {
  switch (step) {
    case 0: Serial.println(F("[M-TEST] 1/4 Both Forward")); break;
    case 1: Serial.println(F("[M-TEST] 2/4 Both Backward")); break;
    case 2: Serial.println(F("[M-TEST] 3/4 Left Motor")); break;
    case 3: Serial.println(F("[M-TEST] 4/4 Right Motor")); break;
  }
}

static bool checkSupplyBrownout() {
  const uint32_t now = millis();
  if (now - lastPwrCheckMs < 1000UL) {
    return false;
  }
  lastPwrCheckMs = now;
  const uint16_t vccMv = LCDMenu::readNanoVccMv();
  if (vccMv > 0 && vccMv < PWR_LOW_STOP_MV) {
    lowPwrStreak++;
    if (lowPwrStreak >= 2) {
      motors.stopAndStandby();
      currentMode = RobotMode::POWER_FAULT;
      menu.drawPowerFaultScreen(vccMv);
      menu.clearButtonEventsAndLock(BTN_LOCKOUT_MS);
      Serial.print(F("[PWR] Critical brownout! Rail="));
      Serial.print(vccMv);
      Serial.println(F(" mV -> Motors OFF"));
      return true;
    }
  } else {
    lowPwrStreak = 0;
  }
  return false;
}

static void onModeEntered(RobotMode nextMode) {
  lowPwrStreak    = 0;
  lastPwrCheckMs  = millis();
  lastMotorRampMs = millis();

  switch (nextMode) {
    case RobotMode::RUNNING:
      syncSubsystemsWithConfig();
      motors.setDirectionChangeDelay(0);  // Zero blocking delay during PID control
      motors.setMaxSlewStep(MOTOR_SLEW_STEP_RUN);
      pid.reset();
      irSensors.detectInitialPolarity();
      lastError          = 0.0f;
      lastSteerError     = 0.0f;
      lastLineFound      = false;
      lastTrackBlackLine = irSensors.isTrackingBlackLine();
      lineLostActive     = false;
      allActiveStartMs   = 0;
      edgeHoldCount      = 0;
      lastSide           = 0;
      resetBoost();
      turnExitMs         = 0;
      cornerDirSeen      = 0;
      cornerVotes        = 0;
      lastLeftSpd    = 0;
      lastRightSpd   = 0;
      lastPidMs      = millis();
      lastRunOledMs  = 0;
      menu.drawRunningScreen(0.0f, true, 0, 0);  // Draw once before run -> zero I2C stall during PID
      menu.clearButtonEventsAndLock(BTN_LOCKOUT_MS);
      Serial.println(F("[RUN] Line following started"));
      break;

    case RobotMode::MOTOR_TEST:
      syncSubsystemsWithConfig();
      motors.setDirectionChangeDelay(0);
      motors.setMaxSlewStep(0);  // Controlled by 10 ms soft-start ramp in runMotorTestTick()
      motorStepIndex    = 0;
      motorInPause      = false;
      motorStepStartMs  = millis();
      motorLastSecShown = 255;
      menu.clearButtonEventsAndLock(BTN_LOCKOUT_MS);
      logMotorTestStep(0);
      break;

    case RobotMode::CALIBRATING:
      syncSubsystemsWithConfig();
      motors.setDirectionChangeDelay(0);
      motors.setMaxSlewStep(0);  // Controlled by 10 ms soft-start ramp in runCalibrationTick()
      irSensors.beginCalibration();
      calStartMs      = millis();
      calLastSecShown = 255;
      menu.clearButtonEventsAndLock(BTN_LOCKOUT_MS);
      Serial.println(F("[CAL] Full-left rotation calibration started"));
      break;

    case RobotMode::MENU:
    case RobotMode::SENSOR_TEST:
    case RobotMode::LINE_LOST:
    case RobotMode::POWER_FAULT:
      motors.setMaxSlewStep(0);
      motors.stopAndStandby();
      break;
  }
}

static void runMotorTestTick() {
  if (menu.wasBackPressed()) {
    motors.stopAndStandby();
    menu.showToast(F("   MOTOR TEST"), F("    STOPPED"), 700);
    currentMode = RobotMode::MENU;
    menu.invalidate();
    return;
  }

  if (checkSupplyBrownout()) {
    return;
  }

  const uint32_t now = millis();
  const uint32_t elapsed = now - motorStepStartMs;

  if (!motorInPause) {
    if (elapsed >= MOTOR_TEST_STEP_MS) {
      motors.stopAndStandby();
      if (motorStepIndex >= 3) {
        Serial.println(F("[M-TEST] Sequence complete"));
        menu.showToast(F("   MOTOR TEST"), F("    COMPLETE!"), 900);
        currentMode = RobotMode::MENU;
        menu.invalidate();
        return;
      }
      motorInPause      = true;
      motorStepStartMs  = now;
      motorLastSecShown = 255;
      return;
    }

    if (now - lastMotorRampMs >= 10UL) {
      lastMotorRampMs = now;
      int16_t tgtL = 0;
      int16_t tgtR = 0;
      getMotorTestTargets(motorStepIndex, tgtL, tgtR);
      motors.stepToward(tgtL, tgtR, MOTOR_SLEW_STEP_TEST);
    }

    const uint8_t secLeft = static_cast<uint8_t>(
        (MOTOR_TEST_STEP_MS - elapsed + 999UL) / 1000UL);
    if (secLeft != motorLastSecShown) {
      motorLastSecShown = secLeft;
      menu.drawMotorTestProgress(motorStepIndex, secLeft);
    }
  } else {
    if (elapsed >= MOTOR_TEST_PAUSE_MS) {
      motorInPause      = false;
      motorStepIndex++;
      motorStepStartMs  = now;
      motorLastSecShown = 255;
      lastMotorRampMs   = now;
      logMotorTestStep(motorStepIndex);
    }
  }
}

static void runCalibrationTick() {
  irSensors.updateCalibration();

  if (menu.wasBackPressed()) {
    motors.stopAndStandby();
    menu.showToast(F("  CALIBRATION"), F("   CANCELLED"), 700);
    currentMode = RobotMode::MENU;
    menu.invalidate();
    return;
  }

  if (checkSupplyBrownout()) {
    return;
  }

  const uint32_t now = millis();
  const uint32_t elapsed = now - calStartMs;
  if (elapsed >= CALIBRATION_DURATION_MS) {
    motors.stopAndStandby();
    irSensors.endCalibration(MIN_CALIBRATION_SPAN);

    if (irSensors.isCalibrated()) {
      Serial.println(F("[CAL] Saved in RAM (clears on power off)"));
      menu.showToast(F(" CALIBRATION OK"), F("  Ready to Run!"), 900);
    } else {
      Serial.println(F("[CAL] Failed: insufficient contrast seen"));
      menu.showToast(F("  CAL FAILED!"), F(" Place over line"), 1100);
    }
    currentMode = RobotMode::MENU;
    menu.invalidate();
    return;
  }

  if (now - lastMotorRampMs >= 10UL) {
    lastMotorRampMs = now;
    motors.stepToward(-static_cast<int16_t>(CAL_ROTATE_PWM),
                      static_cast<int16_t>(CAL_ROTATE_PWM),
                      MOTOR_SLEW_STEP_TEST);
  }

  const uint8_t secLeft = static_cast<uint8_t>(
      (CALIBRATION_DURATION_MS - elapsed + 999UL) / 1000UL);
  if (secLeft != calLastSecShown) {
    calLastSecShown = secLeft;
    menu.drawCalibrationProgress(secLeft);
  }
}

static void runLineFollowerTick() {
  if (checkSupplyBrownout()) {
    return;
  }

  const uint32_t now = millis();
  if (now - lastPidMs < PID_LOOP_INTERVAL_MS) {
    return;
  }
  const uint16_t dtMs = static_cast<uint16_t>(now - lastPidMs);
  lastPidMs = now;

  irSensors.readAll();
  const bool trackBlack = irSensors.isTrackingBlackLine();
  if (trackBlack != lastTrackBlackLine) {
    lastTrackBlackLine = trackBlack;
    pid.reset();  // Prevent derivative kick on Black-on-White <-> White-on-Black transition
  }

  float pos = 0.0f;
  bool found = irSensors.calculateLinePosition(pos);

  // Guard against solid all-black or all-white background masquerading as a giant line
  if (found && irSensors.getActiveCount() >= NUM_IR_SENSORS) {
    if (allActiveStartMs == 0) {
      allActiveStartMs = now | 1UL;
    } else if ((now - allActiveStartMs) >= ALL_ACTIVE_TIMEOUT_MS) {
      found = false;
    }
  } else {
    allActiveStartMs = 0;
  }
  lastLineFound = found;

  const uint8_t activeCnt = irSensors.getActiveCount();

  if (found) {
    lineLostActive = false;
    lastError      = pos;
    const float absPos = fabsf(pos);

    // Latch the side the line was last clearly on. This is the "previous error" used to decide
    // which way to turn back if the bot overshoots and the line disappears.
    if (absPos >= LAST_SIDE_MIN_POS) {
      lastSide = (pos < 0.0f) ? -1 : 1;
    }

    if (absPos >= 20.0f) {
      if (edgeHoldCount < 10) edgeHoldCount++;
      if (edgeHoldCount >= 2) {
        lastSteerError = pos;
      }
    } else {
      edgeHoldCount = 0;
      if (absPos > 1.5f) {
        lastSteerError = 0.82f * lastSteerError + 0.18f * pos;
      }
    }

    // ---- Corner detection (90-degree and angled corners such as a pentagon) ---------------------
    // Bits 0..3 = IR1..IR4 (left half), bits 4..7 = IR5..IR8 (right half).
    // A corner looks like a bar reaching the outer two sensors of ONE side plus at least one more
    // sensor inward, while the opposite outer pair sees nothing.
    {
      const uint8_t mask = irSensors.getLineBitmask();
      int8_t cornerDir = 0;
      if ((mask & 0x03) == 0x03 && (mask & 0x0C) != 0 && (mask & 0xC0) == 0) {
        cornerDir = -1;  // Line turns left
      } else if ((mask & 0xC0) == 0xC0 && (mask & 0x30) != 0 && (mask & 0x03) == 0) {
        cornerDir = 1;   // Line turns right
      }

      if (cornerDir != 0) {
        cornerVotes   = (cornerDir == cornerDirSeen) ? static_cast<uint8_t>(cornerVotes + 1) : 1;
        cornerDirSeen = cornerDir;
      } else {
        cornerVotes   = 0;
        cornerDirSeen = 0;
      }

      if (cornerDir != 0 && cornerVotes >= 2) {
        // 1) Kill forward momentum with a short brake (length scales with speed)
        int16_t brakeMs = (static_cast<int16_t>(config.baseSpeed) + boostExtra - CORNER_BRAKE_BASE) / 5;
        brakeMs = constrain(brakeMs, 0, 30);
        if (brakeMs > 0) {
          motors.shortBrake();
          delay(static_cast<uint16_t>(brakeMs));
        }
        // 2) Resume PID at a reduced exit speed (no creep/pivot: PID steers through the corner)
        resetBoost();
        lastSide      = cornerDir;
        turnExitMs    = millis() | 1UL;
        cornerVotes   = 0;
        cornerDirSeen = 0;
        pid.reset();
      }
    }

    const float correction = pid.compute(pos, dtMs);
    const int16_t maxSpd   = static_cast<int16_t>(config.maxSpeed);
    const int16_t minSpd   = config.minSpeed;

    // Speed-scaled curve braking: the faster the base speed, the harder we slow down as the
    // line moves off-center, down to a corner floor (~38% of base, min 45). Full brake by |pos|=25,
    // which is where a 90-degree corner shows up on the outer sensors.
    // Straight-line boost: ramp up only after a sustained centered run, drop at the first drift
    const int16_t cruiseSpd = static_cast<int16_t>(config.baseSpeed);
    const int16_t boostCap  = (static_cast<int16_t>(STRAIGHT_BOOST_SPEED) > cruiseSpd)
                                  ? static_cast<int16_t>(STRAIGHT_BOOST_SPEED - cruiseSpd) : 0;
    if (absPos > STRAIGHT_BREAK_POS) {
      resetBoost();
    } else if (absPos <= STRAIGHT_CENTER_POS) {
      if (straightStartMs == 0) {
        straightStartMs = now | 1UL;
      } else if ((now - straightStartMs) >= STRAIGHT_BOOST_AFTER_MS && boostExtra < boostCap) {
        boostExtra += STRAIGHT_BOOST_STEP;
        if (boostExtra > boostCap) boostExtra = boostCap;
      }
    }
    const int16_t baseSpd  = cruiseSpd + boostExtra;
    int16_t cornerFloor    = static_cast<int16_t>(baseSpd * 3 / 8);
    if (cornerFloor < 45) cornerFloor = 45;
    if (cornerFloor > baseSpd) cornerFloor = baseSpd;
    float t = absPos * (1.0f / 25.0f);
    if (t > 1.0f) t = 1.0f;
    const float brake = t * (0.4f + 0.6f * t);  // gentle near center, strong at the edge
    int16_t effectiveBase = baseSpd - static_cast<int16_t>((baseSpd - cornerFloor) * brake);

    // Gentle re-acceleration right after a corner turn
    if (turnExitMs != 0 && (now - turnExitMs) < TURN_EXIT_RAMP_MS &&
        effectiveBase > static_cast<int16_t>(TURN_EXIT_SPEED)) {
      effectiveBase = static_cast<int16_t>(TURN_EXIT_SPEED);
    }

    // Whole bar over one colour (surface change, e.g. black-on-white -> white-on-black): there is
    // no line information, so crawl straight and wait for the polarity switch instead of steering.
    if (activeCnt >= NUM_IR_SENSORS) {
      resetBoost();
      if (effectiveBase > static_cast<int16_t>(ALL_ACTIVE_SPEED)) {
        effectiveBase = static_cast<int16_t>(ALL_ACTIVE_SPEED);
      }
    }

    const int16_t tgtLeft  = constrain(static_cast<int16_t>(effectiveBase + correction), minSpd, maxSpd);
    const int16_t tgtRight = constrain(static_cast<int16_t>(effectiveBase - correction), minSpd, maxSpd);

    motors.setSpeeds(tgtLeft, tgtRight);
    lastLeftSpd  = motors.getLeftSpeed();
    lastRightSpd = motors.getRightSpeed();
  } else {
    edgeHoldCount = 0;
    resetBoost();

    if (!lineLostActive) {
      lineLostActive  = true;
      lineLostStartMs = now;
      pid.reset();  // Clean re-lock without derivative kick when sensor catches the line
    }

    const uint32_t lostElapsed = now - lineLostStartMs;
    if (lostElapsed >= config.lineLossTimeoutMs) {
      motors.stopAndStandby();
      lastLeftSpd  = 0;
      lastRightSpd = 0;
      currentMode  = RobotMode::LINE_LOST;
      menu.drawLineLostScreen();
      menu.clearButtonEventsAndLock(BTN_LOCKOUT_MS);
      Serial.println(F("[STOP] Line lost timeout -> STBY LOW"));
      return;
    }

    // Overshoot recovery: ALWAYS turn back toward the side the line was last on (previous error).
    // It never reverses direction, so the bot cannot swing around and run the track backwards.
    // If the line is not re-found within RECOVER_MAX_MS the bot stops instead of searching blindly.
    if (lostElapsed >= RECOVER_MAX_MS) {
      motors.stopAndStandby();
      lastLeftSpd  = 0;
      lastRightSpd = 0;
      currentMode  = RobotMode::LINE_LOST;
      menu.drawLineLostScreen();
      menu.clearButtonEventsAndLock(BTN_LOCKOUT_MS);
      Serial.println(F("[STOP] Line not re-found -> STBY LOW"));
      return;
    }

    int8_t side = lastSide;
    if (side == 0) {
      side = (lastSteerError < 0.0f) ? -1 : 1;
    }
    int16_t tgtLeft  = RECOVER_OUTER_PWM;
    int16_t tgtRight = RECOVER_INNER_PWM;
    if (side < 0) {          // Line was on the left -> turn left (right wheel drives)
      tgtLeft  = RECOVER_INNER_PWM;
      tgtRight = RECOVER_OUTER_PWM;
    }
    motors.setSpeeds(tgtLeft, tgtRight);
    lastLeftSpd  = motors.getLeftSpeed();
    lastRightSpd = motors.getRightSpeed();
  }
}

void setup() {
  motors.begin();
  delay(120);  // Allow buck converter and OLED/IR rail capacitors to stabilize at boot

  Serial.begin(SERIAL_BAUD_RATE);
  LCDMenu::loadConfigFromEEPROM(config);

  // Start uncalibrated on every boot (power disconnect erases calibration!)
  irSensors.begin(config.useAnalogRead ? SensorReadMode::ANALOG : SensorReadMode::DIGITAL,
                  config.activeHighOnDark,
                  DEFAULT_TRACK_BLACK_LINE,
                  DEFAULT_IR_THRESHOLD);
  syncSubsystemsWithConfig();

  menu.begin();

  Serial.println(F("\n=== ARDUINO NANO LINE FOLLOWER (CATALOG READY) ==="));
  Serial.print(F("[PWR] Nano 5V rail = "));
  Serial.print(LCDMenu::readNanoVccMv());
  Serial.println(F(" mV"));
  Serial.print(F("[BTN] Idle states: D3="));
  Serial.print(digitalRead(PIN_BTN_DOWN) == HIGH ? F("HIGH") : F("LOW"));
  Serial.print(F(" D11="));
  Serial.print(digitalRead(PIN_BTN_ENTER) == HIGH ? F("HIGH") : F("LOW"));
  Serial.print(F(" D12="));
  Serial.println(digitalRead(PIN_BTN_BACK) == HIGH ? F("HIGH") : F("LOW"));
  Serial.println(menu.isOledReady() ? F("[OLED] Catalog displayed cleanly.")
                                    : F("[WARN] OLED not detected on A4/A5."));
  Serial.println(F("Motors OFF (STBY=LOW). Calibration cleared (RAM-only)."));

  // Hardware watchdog: if the firmware ever hangs (I2C lock-up from battery/motor noise, etc.)
  // the Nano auto-resets in 2 s and the motors come back OFF (STBY=LOW at boot).
  wdt_enable(WDTO_2S);
}

void loop() {
  wdt_reset();
  currentMode = menu.update(currentMode, lastError, lastLineFound);

  if (currentMode != previousMode) {
    onModeEntered(currentMode);
    previousMode = currentMode;
  }

  switch (currentMode) {
    case RobotMode::MOTOR_TEST:
      runMotorTestTick();
      break;

    case RobotMode::CALIBRATING:
      runCalibrationTick();
      break;

    case RobotMode::RUNNING:
      runLineFollowerTick();
      break;

    default:
      break;
  }
}
