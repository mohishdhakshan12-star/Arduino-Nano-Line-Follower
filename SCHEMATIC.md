# Schematic and Interconnections

Block-level schematic for the Arduino Nano 8-IR PID Line Follower.

## System diagram

```mermaid
graph LR
    subgraph Power[Power]
        BAT[XT60 battery] --> FUSE[Fuse]
        FUSE --> SW[DPDT switch]
        SW -->|Switched +| BUCK[5 V buck converter]
        SW -->|Switched +| VM[TB6612 VM]
    end

    subgraph Logic[Logic core]
        NANO[Arduino Nano ATmega328P]
        OLED[SSD1306 OLED 128x64]
        B1[DOWN D3]
        B2[ENTER D11]
        B3[BACK D12]
        NANO ---|A4 SDA, A5 SCL| OLED
        B1 --- NANO
        B2 --- NANO
        B3 --- NANO
    end

    subgraph Drive[Motor drive]
        TB[TB6612FNG]
        ML[Left motor]
        MR[Right motor]
        TB --- ML
        TB --- MR
    end

    subgraph Sense[Sensing]
        IR[8-IR array<br/>IR1..IR8]
    end

    BUCK -->|5 V| NANO
    BUCK -->|5 V| OLED
    BUCK -->|5 V| TB
    BUCK -->|5 V| IR
    VM --> TB
    NANO -->|D4 STBY, D5/D7/D8 left, D6/D9/D10 right| TB
    IR -->|A0-A3, A6, A7, D13, D2| NANO
```

## Pin interconnection table

| Nano pin | Connects to | Direction |
| :--- | :--- | :--- |
| D2 | IR8 (rightmost sensor) | in |
| D3 | DOWN button to GND | in (pull-up) |
| D4 | TB6612 `STBY` | out |
| D5 | TB6612 `PWMA` | out (PWM) |
| D6 | TB6612 `PWMB` | out (PWM) |
| D7 | TB6612 `AIN1` | out |
| D8 | TB6612 `AIN2` | out |
| D9 | TB6612 `BIN1` | out |
| D10 | TB6612 `BIN2` | out |
| D11 | ENTER button to GND | in (pull-up) |
| D12 | BACK button to GND | in (pull-up) |
| D13 | IR7 | in |
| A0 | IR1 (leftmost sensor) | in (ADC) |
| A1 | IR2 | in (ADC) |
| A2 | IR3 | in (ADC) |
| A3 | IR4 | in (ADC) |
| A4 | OLED `SDA` | I2C |
| A5 | OLED `SCL` | I2C |
| A6 | IR5 | in (ADC, analog-only) |
| A7 | IR6 | in (ADC, analog-only) |
| 5V | Buck `OUT+` | power in |
| GND | Common GND | power |
| VIN | not connected | |

## Power rails

| Rail | Source | Feeds |
| :--- | :--- | :--- |
| Switched + (battery) | Fuse and DPDT pole 1 | Buck `IN+`, TB6612 `VM` |
| 5 V logic | Buck `OUT+` | Nano `5V`, TB6612 `VCC`, OLED `VCC`, IR array `VCC` |
| Common GND | DPDT pole 2 and buck `OUT-` | Every module |

## Firmware data flow

```mermaid
graph TD
    IRS[IRSensor: read, normalise, polarity] --> POS[Line position -35..+35]
    POS --> DET{Corner pattern?}
    DET -->|yes| BRK[Short brake]
    DET -->|no| PID
    BRK --> PID[PIDController: P + D]
    PID --> MIX[Speed mix + curve braking + straight boost]
    MIX --> MOT[MotorControl: TB6612 PWM]
    POS -->|line lost| REC[Recover toward last side, stop after 1.2 s]
    REC --> MOT
```
