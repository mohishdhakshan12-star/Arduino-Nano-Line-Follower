# Stage 1 Motor Test Verification Record

Use this checklist while running `Stage1_Motor_Test.ino` at **115200 baud** (Newline or Both NL & CR) with the robot chassis elevated so the wheels spin freely.

## 1. Pre-Power Checks
- [ ] Battery VM connected to TB6612FNG `VM` (not 5V logic rail).
- [ ] Buck converter 5V connected to Arduino Nano `5V` and TB6612FNG `VCC`.
- [ ] Common `GND` shared between Battery, Buck Converter, Arduino Nano, and TB6612FNG.
- [ ] TB6612FNG wiring matches:
  - `PWMA = D5`, `AIN1 = D7`, `AIN2 = D8`
  - `PWMB = D6`, `BIN1 = D9`, `BIN2 = D10`
  - `STBY = D4`
- [ ] On power-up / reset, motors remain completely motionless (`STBY = LOW`).

## 2. Independent Channel & Direction Verification
Start at the default safe speed (`PWM = 80`). Increase slightly with `+` if the wheels do not overcome static friction.

1. Send **`2`** (Left motor only):
   - Which physical wheel spun? Left / Right
   - If the **Right** wheel spun instead of Left: send **`w`** (`SWAP_MOTOR_CHANNELS = true`) or physically swap AO1/AO2 with BO1/BO2.
   - Which direction did the Left wheel spin? Forward / Backward
   - If Backward: send **`l`** (`LEFT_MOTOR_INVERTED = true`) or physically swap `AO1` and `AO2`.
   - Re-test **`2`** to confirm the Left wheel spins Forward.

2. Send **`3`** (Right motor only):
   - Which direction did the Right wheel spin? Forward / Backward
   - If Backward: send **`k`** (`RIGHT_MOTOR_INVERTED = true`) or physically swap `BO1` and `BO2`.
   - Re-test **`3`** to confirm the Right wheel spins Forward.

3. Send **`1`**, **`4`**, **`5`**, **`6`**, **`7`** (or run **`a`** for the automated 7-step sequence):
   - [ ] Test 1: Both wheels forward
   - [ ] Test 2: Left wheel only forward
   - [ ] Test 3: Right wheel only forward
   - [ ] Test 4: Both wheels backward
   - [ ] Test 5: Left forward, Right backward (robot pivots clockwise / right)
   - [ ] Test 6: Left backward, Right forward (robot pivots counter-clockwise / left)
   - [ ] Test 7: Both motors stop and `STBY` goes `LOW`
   - [ ] Safety timeout automatically stops motors after timeout (`STBY = LOW`)

## 3. Speed Response Test
Run **`r`** (Speed Ramp 0 → 255) and record:

| Metric | Left Motor | Right Motor | Notes |
| --- | --- | --- | --- |
| Minimum PWM to start spinning (deadband) | _TBD_ | _TBD_ | Use this to set `Minimum Speed` later |
| Smooth low-speed PWM | _TBD_ | _TBD_ | Good starting `Base Speed` |
| Max safe speed PWM | _TBD_ | _TBD_ | Avoid brownouts / wheel slip |
| Symmetry (do both spin at similar RPM?) | _TBD_ | _TBD_ | Note any noticeable drift |

## 4. Confirmed Configuration Results (Verified on Hardware)
- **Status**: VERIFIED — All 7 motor tests passed smoothly at `PWM = 80`.
- **Correct Left Motor Direction (`DEFAULT_LEFT_MOTOR_INVERTED`)**: `false`
- **Correct Right Motor Direction (`DEFAULT_RIGHT_MOTOR_INVERTED`)**: `false`
- **Channel Swap Required (`DEFAULT_SWAP_MOTOR_CHANNELS`)**: `false`
- **Wiring Corrections Made**: Moved 8th IR sensor off `D0` to `D2` (removing UP button) so USB Serial uploading on `D0`/`D1` works reliably.
- **Voltage / Brownout Observations**: None observed at `PWM = 80`.
