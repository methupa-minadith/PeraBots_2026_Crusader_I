# Crusader - I — Step 1 Bench Test Checklist

Run these tests in order over the **`UART` USB-C (`COM8`)** port (`115200` baud; `ARDUINO_USB_CDC_ON_BOOT=0`, keeping GPIO 43/44 for Serial and repurposing GPIO 19/20 for `Wire1` IMU) after flashing (`pio run -t upload` then `pio device monitor`).
**Complete hardware checks 1–12 before running floor integration test 13.**

---

- [ ] **1. Onboard RGB LED vs Lift Servo Pin Check (`GPIO 38` vs `GPIO 48`)**
  - **Prep:** Unplug the lift servo signal wire (or power off Buck 2).
  - **Command:** `rgb 48` then `rgb 38`
  - **Expected:** Exactly one pin lights the onboard green LED for 2 seconds. Set `PIN_RGB_LED` to that pin and `PIN_LIFT` to the **other** pin in `include/pins.h`, then rebuild and re-flash.

- [ ] **2. Dual I²C Bus & MCP23017 XSHUT Address Scan**
  - **Command:** `i2cscan` (or `i2cscan raw` to scan without re-running XSHUT init)
  - **Expected:** Runs the `GPB0–GPB4` XSHUT boot sequence and scans `0x01–0x7E` on both buses, showing `8/8`: `Wire` (`GPIO 17/18`) → `0x20` (MCP23017), `0x29` (TCS34725), `0x30–0x34` (5× VL53L0X); `Wire1` (`GPIO 19/20`) → `0x68` (MPU6050).

- [ ] **3. Non-Moving Self-Test**
  - **Command:** `diag`
  - **Expected:** All I²C devices (`MCP23017` on `Wire`, `MPU6050` on `Wire1` accepting `0x68` or `0x75`, `ToF0–ToF4` on `0x30–0x34`, `TCS34725` on `0x29`) report `PASS`; `Battery` and `Line Array` report `PASS` (or expected `WARN` if running USB-only).

- [ ] **4. MCP23017 UI (Buttons, Limit Switch, LEDs, Buzzer)**
  - **Command:** `ui` (also spot-check `led green on`, `led blue on`, `buzz 150 2`)
  - **Expected:** Pressing `START` lights Green LED; pressing `CAL` lights Blue LED; pressing jaw `LIMIT` (`GPA2`) lights both LEDs; pressing `MODE` produces a short beep; state changes print cleanly with no bounce.

- [ ] **5. Battery Voltage Monitor (`GPIO 9`)**
  - **Command:** `batt` (or `batt stream`)
  - **Expected:** With 3S LiPo connected and switched ON, reported voltage matches a multimeter on the `+12 V` bus. Trim `cfg::BATT_CAL_FACTOR` in `include/robot_settings.h` if needed. Confirm `< 10.8 V` flags `LOW`.

- [ ] **6. Grip & Lift Servos (`MG90S` / `MG995`)**
  - **Prep:** Confirm Step 1 pin assignment, power ON Buck 2 (`5.0 V`), start near stowed/open to avoid mechanical binding.
  - **Command:** `lift stow`, `lift carry`, `lift pickup`, `grip open`, `grip cube`, `grip cyl`, `grip` (verify `limit(GPA2)` when holding a test piece), `stop`
  - **Expected:** Smooth slew-rate motion after the initial move (no brownout/reset), clean `off`/`stop` detach, and record calibrated angles in `include/robot_settings.h`.

- [ ] **7. Drive Motors (`TB6612FNG` @ `20 kHz`)**
  - **Prep:** Place robot on a stand with wheels lifted off the bench; Buck 1 (`6.0 V`) ON.
  - **Command:** `motor 30 30 800`, `motor -30 -30 800`, `motor 30 0 800`, `motor 0 30 800`
  - **Expected:** Both wheels spin forward on positive `%` and stop cleanly after `800 ms` (or immediately on keypress / `stop`). Adjust `cfg::INVERT_LEFT_MOTOR` / `cfg::INVERT_RIGHT_MOTOR` if either side is reversed.

- [ ] **8. Quadrature Encoders (`x4`)**
  - **Command:** `enc` (and `enc reset`)
  - **Expected:** Turning each wheel forward by hand increments its count positively and smoothly; reversing decrements it. Adjust `cfg::INVERT_LEFT_ENC` / `cfg::INVERT_RIGHT_ENC` if reversed. Record counts per revolution and `COUNTS_PER_MM`.

- [ ] **9. 8-Channel Line Sensor Array (`QTR-8A` Clone)**
  - **Command:** `line`
  - **Expected:** Moving a `20 mm` black tape line left-to-right across `D1–D8` shifts the bar graph smoothly across all 8 channels and moves `pos` from `-3500` to `+3500` with `det=1`. Verify `cfg::LINE_BLACK_IS_HIGH` and check that readings are neither pegged at `0` nor saturated at `4095` (confirm `3.3 V` solder jumper / divider mode).

- [ ] **10. MPU6050 IMU & Yaw Integration**
  - **Command:** `imu`, then `imu cal` (robot stationary), then `imu yaw`
  - **Expected:** `WHO_AM_I` (`0x68` or `0x75`) is `ACCEPTED`; accel Z reads `~+1.0 g` flat; after `imu cal`, yaw stays near `0°` at rest and reads `~±90°` / `~±360°` on physical reference turns. Update `cfg::GYRO_Z_SCALE` if off.

- [ ] **11. 5× VL53L0X ToF Array (`MCP23017 GPB0–GPB4 XSHUT → 0x30–0x34`)**
  - **Command:** `tof` (and `tof 0` .. `tof 4`)
  - **Expected:** Placing a flat target at a known distance (`100 mm` / `200 mm`) in front of each sensor (`F0@0x30`, `FL+45@0x31`, `FR-45@0x32`, `L+90@0x33`, `R-90@0x34`) updates only that sensor accurately with no timeouts. Record per-sensor `cfg::TOF_OFFSET_MM` trims.

- [ ] **12. Downward TCS34725 Color Sensor (Main Bus `0x29`)**
  - **Command:** `color`
  - **Expected:** ID `0x44` or `0x4D` is `ACCEPTED`. Normalized `r/g/b` ratios clearly separate arena **blue** tiles, **green** tiles, and neutral floor. Record updated `cfg::COLOR_*` thresholds in `include/robot_settings.h`.

- [ ] **13. Section 1 Obstacle-Avoidance Integration Run**
  - **(a) Bench test (wheels lifted off bench):**
    1. Type `run1` (or press `START`) — wait for 2 beeps and solid Green LED.
    2. After the `1.5 s` hand-clearance delay, both wheels should spin forward cleanly (`CRUISE`).
    3. Rotate the robot by hand to the **LEFT (CCW)**: `YAW` must **increase** (`+`) and the **left wheel should speed up** (steering right to restore `0°`). If `YAW` decreases on CCW rotation, flip `cfg::INVERT_GYRO_Z` in `include/robot_settings.h`.
    4. Hold a hand ~`150 mm` in front of `F0`: state switches to `AVOID_L` or `AVOID_R` toward the more open side.
    5. Press `START` or send `s`: motors stop immediately (`STBY LOW`) and Blue LED turns ON.
  - **(b) Floor run on 3S LiPo battery:**
    - Place among `100 mm` cubes (`~250 mm` passages), press `START`, and watch the 5 Hz log (`STATE | F0 FL FR L R | YAW TGT | PWM L/R | ENC L/R | VBAT`) for smooth threading, obstacle avoidance, and stuck/too-close recovery.
