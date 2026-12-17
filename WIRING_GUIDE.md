# Wiring and Assembly Guide

Terminal-by-terminal wiring for the **Arduino Nano 8-IR PID Line Follower** (OLED menu build). Pin numbers come from `firmware/Arduino_Line_Follower/Configuration.h`.

---

## 1. Power distribution

1. **Battery lead**: XT60 pigtail with an inline blade fuse on the **positive** wire, close to the connector. Size the fuse from the motor stall current plus about 1 A (typically 3-5 A).
2. **DPDT main switch** (switches both rails):
   - Pole 1: fused battery `+` in, **Switched +** rail out.
   - Pole 2: battery `-` in, **Switched GND** rail out.
   - Verify the switch contacts with a multimeter before soldering.
3. **Buck converter** (do this before connecting any electronics):
   - `IN+` to Switched +, `IN-` to Switched GND.
   - Power on and adjust the trimpot until `OUT+` to `OUT-` reads exactly **5.00 V**. Power off.
4. **5 V logic rail** (`OUT+`) feeds: Nano **5V pin** (never `VIN`), TB6612 `VCC`, OLED `VCC`, IR sensor array `VCC`.
5. **Common ground** (`OUT-` / Switched GND) ties: Nano `GND`, TB6612 `GND`, OLED `GND`, IR array `GND`, buttons.
6. **Motor supply**: Switched + goes to TB6612 `VM` only. Never power motors from the Nano `5V` pin.

---

## 2. TB6612FNG motor driver

| TB6612 pin | Connect to | Notes |
| :--- | :--- | :--- |
| `VM` | Switched + rail | Battery voltage (max 13.5 V) |
| `VCC` | 5 V buck `OUT+` | Logic supply |
| `GND` | Common GND | |
| `STBY` | Nano **D4** | HIGH = active, LOW = standby (motors off) |
| `PWMA` | Nano **D5** | Left motor speed (PWM) |
| `AIN1` / `AIN2` | Nano **D7** / **D8** | Left motor direction |
| `AO1` / `AO2` | Left motor | |
| `PWMB` | Nano **D6** | Right motor speed (PWM) |
| `BIN1` / `BIN2` | Nano **D9** / **D10** | Right motor direction |
| `BO1` / `BO2` | Right motor | |

Direction is corrected in software: the left motor is inverted (`DEFAULT_LEFT_INVERTED = true`), the right is not. If a motor runs backwards, swap its two wires or change the flag in `Configuration.h` and bump `EEPROM_CONFIG_VERSION`.

| IN1 | IN2 | Result |
| :---: | :---: | :--- |
| H | L | Forward (PWM) |
| L | H | Reverse (PWM) |
| L | L | Coast |
| H | H | **Short brake** (used by the corner brake) |

---

## 3. OLED display (SSD1306 128x64, I2C)

| OLED pin | Nano pin |
| :--- | :--- |
| `VCC` | 5V |
| `GND` | GND |
| `SDA` | A4 |
| `SCL` | A5 |

The I2C address is `0x3C` (`0x3D` is tried as a fallback). If the screen stays blank, upload `firmware/stages/OLED_Hi_Test` to check the wiring and address.

---

## 4. Menu buttons

Each button connects a Nano pin to GND. Internal pull-ups are used, so no resistors are needed.

| Button | Nano pin | Menu | Editor / run |
| :--- | :--- | :--- | :--- |
| `DOWN` | D3 | Next item | Decrease value |
| `ENTER` | D11 | Select / start | Increase value |
| `BACK` | D12 | Return | Save and exit / **emergency stop** |

D2 is used by IR8, so there is no UP button.

---

## 5. 8-channel IR sensor array

Power the array from the 5 V rail and common GND. Outputs, left to right:

| Sensor | Nano pin | Type | Weight |
| :--- | :--- | :--- | :---: |
| IR1 (leftmost) | A0 | analog | -35 |
| IR2 | A1 | analog | -25 |
| IR3 | A2 | analog | -15 |
| IR4 | A3 | analog | -5 |
| IR5 | A6 | analog-only | +5 |
| IR6 | A7 | analog-only | +15 |
| IR7 | D13 | digital | +25 |
| IR8 (rightmost) | D2 | digital | +35 |

The bar is 80 x 40 mm with about 10 mm between sensors. Mount it low and flat, a few millimetres above the floor, and as far forward of the axle as practical: more distance gives the bot more warning before a corner.

---

## 6. Pre-power checks

1. Check battery polarity at the XT60 with a multimeter.
2. Confirm the battery voltage is within the buck converter and TB6612 ratings.
3. With the battery disconnected and the switch ON, check there is no short between Switched + and GND.
4. Confirm common ground continuity between Nano, TB6612, OLED, sensors and buck `OUT-`.
5. First power-up with the wheels lifted off the ground. The motors must stay off until you start a run or test from the menu.
