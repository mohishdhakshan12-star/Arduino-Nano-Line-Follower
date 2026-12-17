# Arduino Nano 8-IR PID Line Follower

An **Arduino Nano (ATmega328P)** line-follower robot with an **8-sensor IR array**, **PID steering**, a **TB6612FNG** motor driver and an **OLED menu** (SSD1306 128x64) for tuning on the track without a laptop. It follows both **black-on-white** and **white-on-black** lines.

> The repository previously described an early 16x2 LCD / 6-sensor / 4-button prototype. It now matches the robot as built: OLED, 8 IR sensors and 3 buttons.

---

## Features

- 8-sensor weighted line position (analog + digital sensors), calibrated at the start of every session.
- PID steering with a filtered derivative term and speed-scaled braking before curves.
- **Straight-line boost**: cruises at the menu speed and only accelerates after the line has stayed centered, dropping back to cruise at the first drift or corner.
- **Corner brake**: a short electrical brake (TB6612 short-brake) when a sharp corner is detected.
- **Overshoot recovery**: when the line vanishes, the bot always turns back toward the side the line was last on. It never reverses direction, and it stops if the line is not re-found.
- **Auto line colour** (black-on-white / white-on-black), including mid-track surface changes. It can be forced in `Configuration.h`.
- OLED menu: Run, P value, D value, Speed, Motor Test, Sensor Test, Calibration. P, D and Speed are saved in EEPROM.
- Safety: motors stay in standby (`STBY = LOW`) at power-up, a watchdog resets a hung firmware, brown-out protection stops the motors if the 5 V rail sags, and BACK is an emergency stop.

---

## Repository structure

```
.
├── README.md                 # This file
├── WIRING_GUIDE.md           # Terminal-by-terminal wiring instructions
├── SCHEMATIC.md              # Block diagram and pin interconnection tables
├── .gitignore
└── firmware/
    ├── Arduino_Line_Follower/        # MAIN firmware (OLED menu + PID line follower)
    │   ├── Arduino_Line_Follower.ino   # setup/loop, run loop, recovery, calibration, tests
    │   ├── Configuration.h             # pins, defaults, every tunable constant
    │   ├── PIDController.{h,cpp}       # PID with filtered derivative
    │   ├── IRSensor.{h,cpp}            # 8-IR reading, calibration, line position, polarity
    │   ├── MotorControl.{h,cpp}        # TB6612FNG driver, slew limit, short brake
    │   ├── LCDMenu.{h,cpp}             # OLED menu, buttons, EEPROM settings
    │   ├── platformio.ini
    │   └── USER_GUIDE.md               # Menu, tuning and troubleshooting
    └── stages/                       # Bring-up programs used to verify each subsystem
        ├── Stage1_Motor_Test/          # Drive motors forward/back/left/right
        ├── Stage2_IR_Sensor_Test/      # Live IR sensor readout
        ├── OLED_Hi_Test/               # OLED wiring / address check
        └── Stage4_Direct_Line_Follower/# No-menu variant: starts 2 s after power-up
```

---

## Hardware

| Part | Notes |
| :--- | :--- |
| Arduino Nano | ATmega328P, 5 V / 16 MHz |
| TB6612FNG | Dual motor driver, `VM` from battery, `VCC` from 5 V buck |
| 2 DC gear motors | Left motor direction is inverted in software (`DEFAULT_LEFT_INVERTED`) |
| 8-channel IR array | `IR1..IR8` left to right. 80 x 40 mm bar, ~10 mm sensor pitch |
| SSD1306 OLED 128x64 (I2C, `0x3C`) | `SDA = A4`, `SCL = A5` |
| 3 push buttons | `DOWN = D3`, `ENTER = D11`, `BACK = D12` (to GND, internal pull-ups) |
| Battery + fuse + DPDT switch + 5 V buck | See [WIRING_GUIDE.md](WIRING_GUIDE.md) |

### Pin map

| Nano pin | Function |
| :--- | :--- |
| D4 | TB6612 `STBY` |
| D5 / D7 / D8 | TB6612 `PWMA` / `AIN1` / `AIN2` (left motor) |
| D6 / D9 / D10 | TB6612 `PWMB` / `BIN1` / `BIN2` (right motor) |
| D3 / D11 / D12 | Buttons DOWN / ENTER / BACK |
| A4 / A5 | OLED SDA / SCL |
| A0, A1, A2, A3 | IR1, IR2, IR3, IR4 (analog) |
| A6, A7 | IR5, IR6 (analog-only pins) |
| D13, D2 | IR7, IR8 (digital) |

Sensor position weights (left to right): `-35, -25, -15, -5, +5, +15, +25, +35`.

---

## Build and upload

The firmware is a [PlatformIO](https://platformio.org/) project (VS Code extension or CLI).

```bash
cd firmware/Arduino_Line_Follower
pio run -t upload          # builds and uploads
pio device monitor         # serial log at 115200 baud
```

1. Set `upload_port` / `monitor_port` in `platformio.ini` to your board's COM port (it is `COM25` in this repo).
2. Library `greiman/SSD1306Ascii` is downloaded automatically.
3. Open **only** the `Arduino_Line_Follower` folder in VS Code (or run `pio` from inside it). If several PlatformIO projects are open, the toolbar uploads whichever project is active, which can be one of the `stages/` programs.

### Using it

1. Power on. The OLED shows the catalog and the motors stay off.
2. Put the bot over the line and run **7. Calibration**. It spins left for 4.5 s and learns the line and floor. Calibration is stored in RAM only and must be redone after every power-off.
3. Adjust **P**, **D** and **Speed** if needed (`DOWN` = minus, `ENTER` = plus, `BACK` = save and exit).
4. Choose **1. Run Robot**. Press `BACK` at any time to stop.

See [firmware/Arduino_Line_Follower/USER_GUIDE.md](firmware/Arduino_Line_Follower/USER_GUIDE.md) for the full menu and tuning guide.

---

## Default tuning

Defaults live in `firmware/Arduino_Line_Follower/Configuration.h`. They apply on first boot, or whenever `EEPROM_CONFIG_VERSION` is bumped.

| Setting | Default | Meaning |
| :--- | :--- | :--- |
| `DEFAULT_KP` / `DEFAULT_KD` | 2.2 / 14.0 | PID gains (also editable in the menu) |
| `DEFAULT_BASE_SPEED` | 120 | Cruise PWM (menu item 4) |
| `DEFAULT_MAX_SPEED` | 230 | PWM clamp, must be at least `STRAIGHT_BOOST_SPEED` |
| `DEFAULT_MIN_SPEED` | -70 | Inner wheel reverse limit while following |
| `STRAIGHT_BOOST_SPEED` | 200 | Top speed on confirmed straights |
| `STRAIGHT_BOOST_AFTER_MS` | 400 | Centered time required before boosting |
| `CORNER_BRAKE_BASE` | 70 | Short-brake length is `(speed - 70) / 5` ms, max 30 ms |
| `RECOVER_OUTER_PWM` / `RECOVER_INNER_PWM` | 100 / -45 | Wheel speeds while searching for a lost line |
| `RECOVER_MAX_MS` | 1200 | Stop if the line is not re-found in this time |
| `LINE_COLOR_MODE` | 0 | 0 auto, 1 force black line, 2 force white line |

---

## Safety

- Never power the motors from the Nano `5V` pin. Motors run from `VM` on the TB6612 only.
- Connect the buck converter output to the Nano `5V` pin, **not** `VIN`. Set it to 5.00 V with a multimeter before connecting electronics.
- Keep all grounds common (Nano, TB6612, OLED, sensors, buck `OUT-`).
- First power-up with the wheels lifted off the ground.
- Fuse the battery positive close to the connector.

---

## Known limits and tuning notes

- Speed 200 on tight 90-degree corners is at the limit of this chassis: the sensor bar sits about 40 mm ahead of the axle, so the bot has very little warning before a corner. The straight-line boost lets it use 200 only where it is safe.
- Moving the sensor bar further forward and using grippier tires improve corner behaviour more than software changes.
- The creep and pivot corner mode tried during development was removed in favour of brake, PID and a side-latched recovery.
