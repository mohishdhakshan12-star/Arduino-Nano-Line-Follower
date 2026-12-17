# Arduino Nano 8-IR PID Line Follower — Pinout, Tuning & Troubleshooting Guide

## 1. Confirmed Hardware Pin Reference (Arduino Nano ATmega328P)

### TB6612FNG Dual Motor Driver
| Signal | Arduino Nano Pin | Notes |
| --- | --- | --- |
| `PWMA` | `D5` | Left motor PWM speed (Timer0) |
| `AIN1` | `D7` | Left motor direction 1 |
| `AIN2` | `D8` | Left motor direction 2 |
| `PWMB` | `D6` | Right motor PWM speed (Timer0) |
| `BIN1` | `D9` | Right motor direction 1 |
| `BIN2` | `D10` | Right motor direction 2 |
| `STBY` | `D4` | `HIGH` = motors enabled, `LOW` = safe standby |
| `VM` / `VCC` / `GND` | Battery / 5V Buck / Common `GND` | Never power `VM` from Nano `5V` |

*Motor direction configuration verified on hardware:* `DEFAULT_LEFT_INVERTED = true`, `DEFAULT_RIGHT_INVERTED = false`, `DEFAULT_SWAP_CHANNELS = false`.

### I2C OLED Display (`GM009605v4.3` — `0x3C`)
| Display Pin | Arduino Nano Pin | Notes |
| --- | --- | --- |
| `VCC` | `5V` | Regulated 5V rail |
| `GND` | `GND` | Common ground |
| `SDA` | `A4` | Hardware I2C SDA |
| `SCL` | `A5` | Hardware I2C SCL |

### Menu Push Buttons (`INPUT_PULLUP`, Active `LOW`)
| Button | Arduino Nano Pin | Menu Function | Editor / Run Function |
| --- | --- | --- | --- |
| `DOWN` | `D3` | Next item (wraps) | Decrease value (`-`) |
| `ENTER` | `D11` | Select / Start | Increase value (`+`) |
| `BACK` | `D12` | Return to menu | Save & Exit / **Emergency Stop Motors** |

### 8-IR Sensor Array (Leftmost `IR1` → Rightmost `IR8`)
| Sensor | Pin | Mode | Position Weight |
| --- | --- | --- | --- |
| `IR1` (Leftmost) | `A0` | ADC (`0..1023`) | `-35` |
| `IR2` | `A1` | ADC (`0..1023`) | `-25` |
| `IR3` | `A2` | ADC (`0..1023`) | `-15` |
| `IR4` | `A3` | ADC (`0..1023`) | `-5` |
| `IR5` | `A6` | Analog-only ADC | `+5` |
| `IR6` | `A7` | Analog-only ADC | `+15` |
| `IR7` | `D13` | Digital (`HIGH`/`LOW`) | `+25` |
| `IR8` (Rightmost) | `D2` | Digital (`HIGH`/`LOW`) | `+35` |

---

## 2. OLED Catalog Workflow (7 Items)
Motors start locked OFF (`STBY = LOW`) on every power-up:
1. **`1. Run Robot [CAL]` / `[RDY]`** — If calibrated in this power session (`[RDY]`), starts line following immediately on `D11`. If not calibrated (`[CAL]`), displays `CALIBRATE FIRST!` and stays safely in the menu. Press `D12` anytime to stop motors (`STBY = LOW`).
2. **`2. P Value`** (`Kp`) — Adjust with `D3 (-)` / `D11 (+)`, press `D12` to save in EEPROM.
3. **`3. D Value`** (`Kd`) — Adjust with `D3 (-)` / `D11 (+)`, press `D12` to save in EEPROM.
4. **`4. Speed`** (`Base Speed`) — Adjust cruising PWM (`0..255`), press `D12` to save in EEPROM.
5. **`5. Motor Test`** — Runs automatically on `D11`: `2s Both Forward` → `2s Both Backward` → `2s Left Motor` → `2s Right Motor` (`D12` stops early).
6. **`6. Sensor Test`** — Live 8-IR bar (`1..8`), auto-detected `BLK` / `WHT` track mode, weighted position, and `A6`/`A7`/`D13`/`D2` status.
7. **`7. Calibration`** — Directly rotates the robot **full left** for `4.5s` while sweeping all 8 sensors across the line and background. Calibration is stored in **RAM only** and is erased automatically when power is disconnected.

---

## 3. Dual-Surface Tracking (Black-on-White & White-on-Black)
`IRSensor::readAll()` detects track polarity in real time across **all enabled sensors (IR1..IR8)**. It switches mode only when **both outermost sensors** agree on the floor colour, so a corner bar on one side cannot flip it:
- Outer pair light and 1–3 sensors dark: **black line on a white floor** (`BLK`).
- Outer pair dark and 3 or more sensors dark, but not all: **white line on a black floor** (`WHT`). The switch is applied after 10 ms.
- When the whole bar sees one colour (for example while crossing a surface change), the bot crawls straight at `ALL_ACTIVE_SPEED` for up to `ALL_ACTIVE_TIMEOUT_MS`, waiting for the polarity switch, instead of steering blindly.
- Force a colour by setting `LINE_COLOR_MODE` in `Configuration.h`: `0` auto, `1` black line, `2` white line.

---

## 4. Run behaviour

- **Cruise and boost**: the bot cruises at menu **Speed**. After the line has stayed within ±`STRAIGHT_CENTER_POS` for `STRAIGHT_BOOST_AFTER_MS`, it ramps up to `STRAIGHT_BOOST_SPEED`. Any drift beyond ±`STRAIGHT_BREAK_POS`, a corner or a lost line drops it straight back to cruise.
- **Curve braking**: base speed falls smoothly as the line moves off-centre, down to about 38 % of the current speed at |position| = 25.
- **Corner brake**: when IR1+IR2 and one more inner sensor (or the mirror image on the right) see the line while the opposite outer pair does not, the motors short-brake for `(speed − CORNER_BRAKE_BASE) / 5` ms (max 30), then the PID steers through at a reduced exit speed.
- **Overshoot recovery**: if the line disappears the bot turns back toward the side the line was last on (remembered once it was ≥ `LAST_SIDE_MIN_POS` off-centre). It never reverses direction. If the line is not found within `RECOVER_MAX_MS` it stops (`LINE LOST` screen).
- **Safety**: `BACK` stops the motors at any time; brown-out below `PWR_LOW_STOP_MV` stops them; a 2 s watchdog resets a hung firmware.

---

## 5. PID Tuning & Troubleshooting

- **Defaults**: `Kp = 2.2`, `Kd = 14.0`, `Speed = 120`, `Max Speed = 230`, `Min Speed = -70`. They load on first boot and whenever `EEPROM_CONFIG_VERSION` is bumped. Later menu changes are saved in EEPROM.
- **Wobbles on straights**: lower **D** by 2, or lower **P** by 0.3.
- **Slow to correct on curves**: raise **P** by 0.5.
- **Overshoots corners**: lower `Speed`, or lower `CORNER_BRAKE_BASE` (longer brake), or lower `STRAIGHT_BOOST_SPEED`.
- **Loses the line after a corner**: raise `RECOVER_INNER_PWM` toward 0, or lower `RECOVER_OUTER_PWM` slightly.
- **Calibration**: run item 7 over the line and the floor every power-up; it is not saved.
- **Direction**: if a motor runs backwards, edit `DEFAULT_LEFT_INVERTED` / `DEFAULT_RIGHT_INVERTED` / `DEFAULT_SWAP_CHANNELS` in `Configuration.h` and bump `EEPROM_CONFIG_VERSION`.
