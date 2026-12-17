/*
 * ============================================================================
 * FULL-SCREEN OLED TEST FOR GM009605v4.3 (Arduino Nano + 0.96" SSD1306 128x64)
 * ============================================================================
 * Auto-detects 0x3C (0x78) or 0x3D (0x7A), performs 9-clock I2C bus recovery,
 * wipes all 8x132 RAM bytes, and fills all 8 rows (21 chars/row).
 * ============================================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include <SSD1306Ascii.h>
#include <SSD1306AsciiWire.h>

constexpr uint8_t PIN_MOTOR_STBY = 4;

SSD1306AsciiWire oled;

static void recoverI2cBus() {
  pinMode(A4, INPUT_PULLUP);
  pinMode(A5, INPUT_PULLUP);
  delayMicroseconds(100);
  if (digitalRead(A4) == LOW && digitalRead(A5) == HIGH) {
    for (uint8_t i = 0; i < 9; i++) {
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
}

static bool probeAddr(uint8_t addr) {
  Wire.beginTransmission(addr);
  return (Wire.endTransmission() == 0);
}

static bool drawn = false;

static void checkAndDraw() {
  recoverI2cBus();
  Wire.begin();
  Wire.setClock(100000L);
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(25000, true);
#endif
  delay(80);

  uint8_t addr = 0;
  if (probeAddr(0x3C))      addr = 0x3C;
  else if (probeAddr(0x3D)) addr = 0x3D;
  else {
    for (uint8_t a = 1; a < 127; a++) {
      if (probeAddr(a)) { addr = a; break; }
    }
  }

  if (addr == 0) {
    Wire.end();
    pinMode(A4, INPUT);
    pinMode(A5, INPUT);
    Serial.print(F("[ERR] GM009605v4.3 not found | A4="));
    Serial.print(analogRead(A4));
    Serial.print(F(" A5="));
    Serial.println(analogRead(A5));
    return;
  }

  Serial.print(F("[OK] GM009605v4.3 found at 0x"));
  Serial.println(addr, HEX);

  oled.begin(&Adafruit128x64, addr);
  oled.ssd1306WriteCmd(0x20);
  oled.ssd1306WriteCmd(0x02);
  oled.setFont(System5x7);
  oled.setContrast(255);

  for (uint8_t p = 0; p < 8; p++) {
    oled.ssd1306WriteCmd(static_cast<uint8_t>(0xB0 | p));
    oled.ssd1306WriteCmd(0x00);
    oled.ssd1306WriteCmd(0x10);
    for (uint8_t c = 0; c < 132; c++) {
      oled.ssd1306WriteRamBuf(0x00);
    }
  }
  oled.ssd1306WriteCmd(0xAF);
  oled.clear();

  char addrLine[22];
  snprintf(addrLine, sizeof(addrLine), "Addr:0x%02X SDA:A4 SCL5", addr);

  oled.setCursor(0, 0); oled.print(F("123456789012345678901"));
  oled.setCursor(0, 1); oled.print(F("== GM009605 v4.3 OK ="));
  oled.setCursor(0, 2); oled.print(F("Arduino Nano ATmega32"));
  oled.setCursor(0, 3); oled.print(F("8-IR PID LineFollower"));
  oled.setCursor(0, 4); oled.print(addrLine);
  oled.setCursor(0, 5); oled.print(F("ABCDEFGHIJKLMNOPQRSTU"));
  oled.setCursor(0, 6); oled.print(F("Full 128x64 Screen OK"));
  oled.setCursor(0, 7); oled.print(F("123456789012345678901"));

  drawn = true;
  Serial.println(F("Full-screen message displayed cleanly."));
}

void setup() {
  digitalWrite(PIN_MOTOR_STBY, LOW);
  pinMode(PIN_MOTOR_STBY, OUTPUT);

  Serial.begin(115200);
  delay(250);
  checkAndDraw();
}

void loop() {
  if (!drawn) {
    delay(1000);
    checkAndDraw();
  }
}
