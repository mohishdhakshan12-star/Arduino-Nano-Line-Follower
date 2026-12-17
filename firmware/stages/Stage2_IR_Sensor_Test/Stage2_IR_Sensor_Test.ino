/*
 * ============================================================================
 * STAGE 2: EIGHT IR SENSOR TEST ON I2C OLED + SERIAL (Arduino Nano - ATmega328P)
 * ============================================================================
 * Boots directly into the live 8-sensor test on the 128x64 I2C OLED (0x3C/0x3D)
 * with zero blocking prompts, hot-plug auto-recovery if the OLED wire is loose,
 * and live Serial Monitor diagnostics (115200 baud).
 *
 * Confirmed Pin Mapping (IR1 Leftmost -> IR8 Rightmost):
 *   A0, A1, A2, A3, A6, A7, D13, D2
 *   I2C OLED: SDA = A4, SCL = A5 (SSD1306 @ 0x3C/0x3D, 100 kHz)
 *   Motors  : STBY (D4) held LOW so motors stay safely off.
 *
 * Optional Serial Keys (115200 baud):
 *   p : Flip polarity (HIGH=BLACK <-> LOW=BLACK)
 *   b : Toggle target line (BLK <-> WHT)
 *   m : Toggle read mode (ANALOG <-> DIGITAL on A0-A3)
 *   c : Run 5-second analog calibration (sweep across black & white)
 * ============================================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include <SSD1306Ascii.h>
#include <SSD1306AsciiWire.h>
#include "SensorTestConfig.h"
#include "IRSensor.h"

IRSensor         irSensors(IR_SENSOR_PINS, NUM_IR_SENSORS);
SSD1306AsciiWire oled;

static uint32_t lastOledUpdateMs = 0;
static uint32_t lastAdcUpdateMs  = 0;
static uint32_t lastSerialMs     = 0;
static uint8_t  lastMask         = 0xFF;  // Force initial draw
static bool     forceRedrawMeta  = true;

static bool     oledReady        = false;
static uint8_t  oledAddr         = OLED_I2C_ADDRESS;

static void handleSerialCommands();
static void runAnalogCalibration();

static bool wireActive = false;

static void startWireSafe() {
  if (!wireActive) {
    Wire.begin();
    Wire.setClock(OLED_I2C_CLOCK);
#if defined(WIRE_HAS_TIMEOUT)
    Wire.setWireTimeout(10000, true);
#endif
    wireActive = true;
  }
}

static void stopWireSafe() {
  if (wireActive) {
    Wire.end();
    wireActive = false;
  }
}

static bool i2cAck(uint8_t addr) {
  if (!wireActive) {
    // Only engage Wire hardware if SDA & SCL are both HIGH (not shorted LOW)
    pinMode(A4, INPUT);
    pinMode(A5, INPUT);
    delayMicroseconds(30);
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

static uint8_t detectOledAddress() {
  if (i2cAck(0x3C)) return 0x3C;
  if (i2cAck(0x3D)) return 0x3D;
  return 0;
}

static uint8_t checkI2cPin(uint8_t pin) {
  digitalWrite(pin, LOW);
  pinMode(pin, OUTPUT);
  delayMicroseconds(30);
  pinMode(pin, INPUT);
  delayMicroseconds(80);
  if (digitalRead(pin) == HIGH) return 2;  // External pull-up

  pinMode(pin, INPUT_PULLUP);
  delayMicroseconds(30);
  const bool high = (digitalRead(pin) == HIGH);
  pinMode(pin, INPUT);
  return high ? 1 : 0;  // 1 = open wire, 0 = GND short
}

static bool bitbangAck(uint8_t sdaPin, uint8_t sclPin, uint8_t addr7Bit) {
  auto sdaH = [&]() { pinMode(sdaPin, INPUT_PULLUP); };
  auto sdaL = [&]() { digitalWrite(sdaPin, LOW); pinMode(sdaPin, OUTPUT); };
  auto sclH = [&]() { pinMode(sclPin, INPUT_PULLUP); delayMicroseconds(20); };
  auto sclL = [&]() { digitalWrite(sclPin, LOW); pinMode(sclPin, OUTPUT); delayMicroseconds(20); };

  sdaH(); sclH(); delayMicroseconds(40);
  sdaL(); delayMicroseconds(20); sclL();
  const uint8_t b0 = static_cast<uint8_t>(addr7Bit << 1);
  for (int8_t b = 7; b >= 0; b--) {
    if ((b0 >> b) & 1) sdaH(); else sdaL();
    sclH(); sclL();
  }
  sdaH(); delayMicroseconds(10); sclH();
  const bool ack = (digitalRead(sdaPin) == LOW);
  sclL(); sdaL(); delayMicroseconds(20); sclH(); sdaH();
  return ack;
}

static void printOledWireDiag() {
  stopWireSafe();
  const uint8_t a4 = checkI2cPin(A4);
  const uint8_t a5 = checkI2cPin(A5);
  const bool slow3C = bitbangAck(A4, A5, 0x3C);
  const bool swap3C = bitbangAck(A5, A4, 0x3C);
  const bool swap3D = bitbangAck(A5, A4, 0x3D);

  Serial.print(F("[OLED DIAG] A4(SDA)="));
  Serial.print(a4 == 2 ? F("OK") : (a4 == 1 ? F("OPEN") : F("GND_SHORT")));
  Serial.print(F(" | A5(SCL)="));
  Serial.println(a5 == 2 ? F("OK") : (a5 == 1 ? F("OPEN") : F("GND_SHORT")));
  if (slow3C) {
    Serial.println(F("[INFO] Slow bitbang ACK at 0x3C succeeded (hardware TWI issue or weak pull-up!)"));
  }
  if (swap3C || swap3D) {
    Serial.println(F("[ERR] OLED found on SWAPPED pins! Swap A4 and A5 wires!"));
  }
}

static void initOledAndStaticLayout(uint8_t addr) {
  oledAddr = addr;
  Serial.print(F("[OLED] Probing/starting 0x"));
  Serial.println(oledAddr, HEX);
  Serial.flush();

#if OLED_USE_SH1106
  oled.begin(&SH1106_128x64, oledAddr);
#else
  oled.begin(&Adafruit128x64, oledAddr);
#endif
  oled.ssd1306WriteCmd(0xD5);
  oled.ssd1306WriteCmd(0xF0);
  oled.ssd1306WriteCmd(0xDB);
  oled.ssd1306WriteCmd(0x20);
  oled.setFont(System5x7);
  oled.setContrast(255);
  delay(100);
  oled.clear();

#if defined(WIRE_HAS_TIMEOUT)
  if (Wire.getWireTimeoutFlag()) {
    Wire.clearWireTimeoutFlag();
    oledReady = false;
    Serial.println(F("[ERR] I2C timeout during OLED init! Check A4/A5."));
    return;
  }
#endif

  // Static header & labels (primary sensor readout placed in crisp rows 4..7)
  oled.setCursor(0, 0);
  oled.print(F("  8-IR SENSOR TEST"));
  oled.setCursor(0, 1);
  oled.print(F("A0-A3 A6 A7 D13 D2"));
  oled.setCursor(0, 3);
  oled.print(F("---------------------"));
  oled.setCursor(0, 4);
  oled.print(F("L  1 2 3 4 5 6 7 8  R"));

  oledReady       = true;
  lastMask        = 0xFF;
  forceRedrawMeta = true;

  Serial.print(F("[OLED] Initialized at 0x"));
  Serial.println(oledAddr, HEX);
}

static bool tryRecoverOled() {
  const uint8_t found = detectOledAddress();
  if (found != 0) {
    initOledAndStaticLayout(found);
    return true;
  }
  return false;
}

void setup() {
  // Keep TB6612FNG motors strictly OFF (STBY = LOW)
  digitalWrite(PIN_MOTOR_STBY_SAFE, LOW);
  pinMode(PIN_MOTOR_STBY_SAFE, OUTPUT);

  Serial.begin(SERIAL_BAUD_RATE);

  irSensors.begin(DEFAULT_USE_ANALOG_READ ? SensorReadMode::ANALOG : SensorReadMode::DIGITAL,
                  DEFAULT_ACTIVE_HIGH_ON_DARK,
                  DEFAULT_TRACK_BLACK_LINE,
                  DEFAULT_ANALOG_THRESHOLD);

  delay(200);
  Serial.println(F("\n=== STAGE 2: 8-IR SENSOR TEST (OLED + SERIAL) ==="));
  Serial.flush();
  if (!tryRecoverOled()) {
    Serial.println(F("[WARN] No OLED ACK at 0x3C/0x3D on A4(SDA)/A5(SCL)!"));
    printOledWireDiag();
  }
  Serial.println(F("Keys: [p] Polarity | [b] Line Color | [m] Mode | [c] Calibrate"));
}

void loop() {
  handleSerialCommands();

  const uint32_t now = millis();
  if (now - lastOledUpdateMs >= OLED_REFRESH_INTERVAL_MS) {
    lastOledUpdateMs = now;
    irSensors.readAll();

    if (!oledReady) {
      tryRecoverOled();
    } else if (!i2cAck(oledAddr)) {
      oledReady = false;
      Serial.println(F("[WARN] OLED disconnected from A4/A5!"));
    }

    if (oledReady) {
      const uint8_t mask = irSensors.getLineBitmask();
      if (mask != lastMask || forceRedrawMeta) {
        lastMask        = mask;
        forceRedrawMeta = false;

        // Row 3 & 4: Binary digits and bar aligned under "1 2 3 4 5 6 7 8"
        char numRow[22];
        char barRow[22];
        numRow[0] = ' ';
        numRow[1] = ' ';
        numRow[2] = '[';
        barRow[0] = ' ';
        barRow[1] = ' ';
        barRow[2] = '[';

        uint8_t idx = 3;
        for (uint8_t i = 0; i < NUM_IR_SENSORS; i++) {
          const bool det = irSensors.isLineDetected(i);
          numRow[idx] = det ? '1' : '0';
          barRow[idx] = det ? '#' : '.';
          idx++;
          if (i < NUM_IR_SENSORS - 1) {
            numRow[idx] = ' ';
            barRow[idx] = ' ';
            idx++;
          }
        }
        numRow[idx] = ']';
        barRow[idx] = ']';
        numRow[idx + 1] = '\0';
        barRow[idx + 1] = '\0';

        oled.setCursor(0, 5);
        oled.print(numRow);
        oled.clearToEOL();

        oled.setCursor(0, 6);
        oled.print(barRow);
        oled.clearToEOL();

        // Row 7: Line color, polarity, and active count
        oled.setCursor(0, 7);
        oled.print(irSensors.isTrackingBlackLine() ? F("BLK") : F("WHT"));
        oled.print(F(" Pol:"));
        oled.print(irSensors.isActiveHighOnDark() ? F("H") : F("L"));
        oled.print(F("  Act:"));
        oled.print(irSensors.getActiveCount());
        oled.print(F("/8"));
        oled.clearToEOL();
      }

      // Row 2: Live raw levels for A6, A7, D13, D2 (refreshed cleanly at ~4 Hz)
      if (now - lastAdcUpdateMs >= OLED_ADC_REFRESH_MS) {
        lastAdcUpdateMs = now;
        char rawLine[22];
        snprintf(rawLine, sizeof(rawLine), "6:%3u 7:%3u 13:%c 2:%c",
                 min(irSensors.getRawValue(4), 999U),
                 min(irSensors.getRawValue(5), 999U),
                 irSensors.isRawHigh(6) ? 'H' : 'L',
                 irSensors.isRawHigh(7) ? 'H' : 'L');
        oled.setCursor(0, 2);
        oled.print(rawLine);
        oled.clearToEOL();
      }
    }
  }

  if (now - lastSerialMs >= SERIAL_REPORT_MS) {
    lastSerialMs = now;
    if (!oledReady) {
      printOledWireDiag();
    }
    irSensors.printSerialReport(Serial);
  }
}

static void handleSerialCommands() {
  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\r' || c == '\n' || c == ' ') continue;

    switch (c) {
      case 'p':
      case 'P':
        irSensors.setActiveHighOnDark(!irSensors.isActiveHighOnDark());
        forceRedrawMeta = true;
        Serial.print(F("\n[CFG] Polarity -> "));
        Serial.println(irSensors.isActiveHighOnDark() ? F("HIGH=BLACK") : F("LOW=BLACK"));
        break;

      case 'b':
      case 'B':
        irSensors.setTrackBlackLine(!irSensors.isTrackingBlackLine());
        forceRedrawMeta = true;
        Serial.print(F("\n[CFG] Target line -> "));
        Serial.println(irSensors.isTrackingBlackLine() ? F("BLACK LINE") : F("WHITE LINE"));
        break;

      case 'm':
      case 'M': {
        const SensorReadMode nextMode =
            (irSensors.getReadMode() == SensorReadMode::DIGITAL) ? SensorReadMode::ANALOG
                                                                 : SensorReadMode::DIGITAL;
        irSensors.setReadMode(nextMode);
        forceRedrawMeta = true;
        Serial.print(F("\n[CFG] Read mode -> "));
        Serial.println(nextMode == SensorReadMode::ANALOG ? F("ANALOG") : F("DIGITAL"));
        break;
      }

      case 'c':
      case 'C':
        runAnalogCalibration();
        break;

      default:
        break;
    }
  }
}

static void runAnalogCalibration() {
  Serial.println(F("\n[CAL] Sweeping sensors 5s across BLACK & WHITE..."));
  if (oledReady) {
    oled.setCursor(0, 7);
    oled.print(F("CALIBRATING 5s..."));
    oled.clearToEOL();
  }

  irSensors.beginCalibration();
  const uint32_t startMs = millis();
  while (millis() - startMs < CALIBRATION_DURATION_MS) {
    irSensors.updateCalibration();
    delay(5);
  }
  irSensors.endCalibration(MIN_CALIBRATION_SPAN);

  Serial.println(F("[CAL] Done! Thresholds:"));
  for (uint8_t i = 0; i < irSensors.getCount(); i++) {
    Serial.print(F("  IR"));
    Serial.print(i + 1);
    Serial.print(F(" ("));
    IRSensor::printPinName(Serial, irSensors.getPin(i));
    Serial.print(F("): "));
    if (IRSensor::isAdcCapablePin(irSensors.getPin(i))) {
      Serial.print(F("min=")); Serial.print(irSensors.getCalMin(i));
      Serial.print(F(" max=")); Serial.print(irSensors.getCalMax(i));
      Serial.print(F(" thr=")); Serial.println(irSensors.getThreshold(i));
    } else {
      Serial.println(F("Digital pin"));
    }
  }
  forceRedrawMeta = true;
}
