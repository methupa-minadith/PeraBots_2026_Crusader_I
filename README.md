# Crusader - I — PeraBots 2026 Phase 2 Autonomous Robot

![Platform](https://img.shields.io/badge/MCU-ESP32--S3%20N16R8-007ACC?style=flat-square&logo=espressif&logoColor=white)
![Framework](https://img.shields.io/badge/Framework-Arduino%20%2F%20PlatformIO-FF6F00?style=flat-square&logo=platformio&logoColor=white)
![Language](https://img.shields.io/badge/Language-C%2B%2B20-00599C?style=flat-square&logo=cplusplus&logoColor=white)
![Event](https://img.shields.io/badge/Competition-PeraBots%202026%20Final-2EA043?style=flat-square)

Autonomous embedded firmware and hardware documentation for **Crusader - I**, built by **Team Blitzkrieg** for the **PeraBots 2026 University Category Final** (Phase 2 — Physical Arena).

> **Related Repository:** Looking for the Phase 1 simulation & algorithm development? See **[PeraBots 2026 — Phase 1 (Simulation)](https://github.com/methupa-minadith/PeraBots_2026_Phase_01)** *(update link if your Phase 1 repo name differs)*.

<!-- Optional: Add photos/GIFs of Crusader - I in docs/images/ and uncomment below
<p align="center">
  <img src="docs/images/crusader_robot.jpg" alt="Crusader - I Robot" width="48%" />
  <img src="docs/images/arena_run.jpg" alt="Crusader - I on Arena" width="48%" />
</p>
-->

---

## Table of Contents

1. [Competition Overview](#1-competition-overview)
2. [Robot Hardware Architecture](#2-robot-hardware-architecture)
3. [Pinout & Dual I²C Bus Map](#3-pinout--dual-i²c-bus-map)
4. [Firmware Architecture](#4-firmware-architecture)
5. [Autonomous Section Algorithms](#5-autonomous-section-algorithms)
6. [Wireless Debug Console, OTA & Bench CLI](#6-wireless-debug-console-ota--bench-cli)
7. [Repository Structure](#7-repository-structure)
8. [Build, Flash & Calibration Guide](#8-build-flash--calibration-guide)
9. [Engineering Highlights & Competition Lessons](#9-engineering-highlights--competition-lessons)

---

## 1. Competition Overview

The **PeraBots 2026 University Category Final** requires a **100% autonomous robot** fitting inside a `200 × 200 × 200 mm` starting envelope to traverse a `2.44 × 3.66 m` three-section arena without external intervention:

| Section | Arena Task | Implemented Strategy |
| :--- | :--- | :--- |
| **Section 1** | **Obstacle Field** (`2.44 × 1.22 m` with `100 mm` cube obstacles) | Real-time `25 mm` log-odds occupancy grid (`98 × 49`) + **A\*** replanning + **Pure Pursuit** + boundary wall-snap + RED transition gate alignment |
| **Section 2** | **Wall Maze** (`9 × 4` grid, `250 mm` cell pitch) with colored dead-end clue tiles | Autonomous frontier exploration + BFS shortest-path solver + drift-mitigated wall alignment/squaring + 4-clue extraction saved to ESP32 **NVS** |
| **Section 3** | **Nine-Point Game Board** (`3 × 3` Lo Shu Magic Square pick-and-place + RED `END` zone) | Clue decoding to winning `(row, col)` cell + hybrid `QTR-8A` line-following & gyro/encoder navigation + ToF-assisted pickup of `50 mm` cube/cylinder + precision placement |

### Match Operation Modes
Physical buttons on the `MCP23017` UI allow judge-compliant operation without a laptop:
- **`MODE` button (`GPA3`):** Cycles between `FULL` (**Cyan** — autonomous `S1 → S2 → S3` handoff), `S1` (**Blue**), `S2` (**Purple**), and `S3` (**Orange**) for individual trial restarts.
- **`CAL` button (`GPA1`):** Executes the official `< 2 min` calibration (MPU6050 gyro Z-bias + TCS34725 white balance) and persists values to ESP32 NVS flash so battery swaps preserve calibration and solved Section 2 clues.
- **`START` button (`GPA0`):** Arms and launches the selected mode (or acts as an instant E-stop while running).

---

## 2. Robot Hardware Architecture

### Core Electronics & Power
- **Microcontroller:** `ESP32-S3-DevKitC-1 N16R8` (dual-core 240 MHz, 16 MB QIO Flash, 8 MB Octal PSRAM).
- **Power System:** `3S LiPo` (`11.1 V` nom / `12.6 V` full, `1200 mAh`, `25C`) → `XT60` → Fuse → `10 A` latching switch → Star distribution bus feeding **3 isolated DC-DC buck converters** with bulk + ceramic decoupling:
  - **Buck 1 (`XL4015` → `6.0 V`):** Drive motors (`TB6612FNG` `VM`)
  - **Buck 2 (`XL4016` → `5.0 V`):** Gripper & lift servos (`MG995` + `MG90S`)
  - **Buck 3 (`LM2596/MP1584` → `5.0 V`):** Logic (`ESP32-S3` VIN)
- **Battery Voltage Sensing:** `47 kΩ / 12 kΩ` resistive divider (`59/12` ratio) on `GPIO 9` (`ADC_11db`, 16-sample averaging, low-battery alert `< 10.8 V`).

### Locomotion & Manipulation
- **Drive Train:** Differential drive with `2× 6 V 200 RPM` N20 micro metal gearmotors, `Ø43 mm` wheels, `160 mm` wheel-to-wheel track width, and `180 mm` outer chassis width (`90 mm` half-width).
- **Motor Driver:** `TB6612FNG` driven at `20 kHz` 10-bit PWM (`0..1023`), active short-brake + `STBY` pull-down on stop/boot.
- **Encoders:** Dual magnetic **x4 quadrature encoders** (`1430 counts/rev`, `10.586 counts/mm`) decoded via IRAM-resident GPIO change interrupts.
- **2-DOF Gripper & Lift Arm:**
  - `MG995` lift servo (`GPIO 38`) + `MG90S` jaw servo (`GPIO 21`) driving a geared parallel four-bar linkage with rubber-padded jaws (`50 mm` cube & `Ø50 mm` cylinder, `100 g` payload basis) that folds upright inside `200 × 200 × 200 mm`.
  - Driven via **14-bit `50 Hz` high-resolution LEDC PWM** (`500–2500 µs` over `20000 µs`) with a `20 ms` frame-synced slew controller (`90 °/s` jaw, `55 °/s` lift) for jerk-free payload handling.

### Sensor Suite
- **5× `VL53L0X` Time-of-Flight Laser Rangefinders:** Arranged at `0°` (`F0`), `+45°` (`FL+45`), `-45°` (`FR-45`), `+90°` (`L+90`), and `-90°` (`R-90`) on `Wire`, sequentially addressed to `0x30–0x34` at boot via `MCP23017` `GPB0–GPB4` XSHUT lines, with per-sensor calibration offsets `{0, -29, -56, -6, -3} mm` and 3-sample median filtering.
- **`MPU6050` 6-Axis IMU:** Isolated on `Wire1` (`0x68`), `±500 dps` yaw integration with `GYRO_Z_SCALE = 0.9854` bench calibration (handles clone chip `WHO_AM_I = 0x75`).
- **`TCS34725` Color Sensor:** Downward-facing RGBC sensor (`0x29` on `Wire`), white-balance normalized (`r', g', b'`) for reliable Red / Green / Blue / White / Black floor classification.
- **`Pololu QTR-8A` Line Sensor Array:** 8-channel analog reflectance array mounted `80 mm` forward of the wheel axle (`GPIO 1, 2, 4, 5, 6, 7, 8, 10`), with per-channel NVS min/max bounds and weighted centroid + intersection (`CROSS`, `L`, `R`) detection.

---

## 3. Pinout & Dual I²C Bus Map

<details>
<summary><strong>Expand Complete ESP32-S3 GPIO & I²C Hardware Map</strong> (verified in <code>include/pins.h</code>)</summary>

### ESP32-S3 GPIOs
| Subsystem | Signal | GPIO | Notes |
| :--- | :--- | :--- | :--- |
| **TB6612FNG Left** | `AIN1 / AIN2 / PWMA` | `11 / 12 / 13` | `20 kHz` 10-bit PWM (`INVERT_LEFT_MOTOR = false`) |
| **TB6612FNG Right** | `BIN1 / BIN2 / PWMB` | `14 / 15 / 16` | `20 kHz` 10-bit PWM (`INVERT_RIGHT_MOTOR = true`) |
| **TB6612FNG Standby** | `STBY` | `47` | External `10 kΩ` pull-down; forced `LOW` at boot |
| **Encoders (x4)** | `L_A / L_B`, `R_A / R_B` | `39 / 40`, `41 / 42` | `INPUT_PULLUP`, `INVERT_RIGHT_ENC = true` |
| **QTR-8A Line Array** | `D1..D8` (analog ADC) | `1, 2, 4, 5, 6, 7, 8, 10` | `ADC_11db`, `LINE_INVERT_ORDER = true` |
| **Battery Monitor** | `BATT_SENSE` | `9` | `47 kΩ / 12 kΩ` divider (`ADC_11db`) |
| **Gripper & Lift** | `GRIP` (`MG90S`) / `LIFT` (`MG995`) | `21` / `38` | `50 Hz`, 14-bit LEDC PWM (`500–2500 µs`) |
| **Status LED** | `PIN_RGB_LED` (WS2812) | `48` | Onboard RGB mode & state indicator |
| **I²C Bus 0 (`Wire`)** | `SDA / SCL` | `17 / 18` | `100 kHz`: `MCP23017`, `TCS34725`, `5× VL53L0X` |
| **I²C Bus 1 (`Wire1`)** | `SDA / SCL` | `19 / 20` | `100 kHz`: Isolated `MPU6050` IMU |
| **Restricted GPIOs** | Boot / PSRAM / UART0 | `0, 3, 35–37, 43–46` | Enforced via `static_assert` in `include/pins.h` |

### I²C Addresses & `MCP23017` Bit Map
| Bus | Device | 7-Bit Address | Details |
| :--- | :--- | :--- | :--- |
| `Wire` | `MCP23017` | `0x20` | `GPA0..3`: `START`, `CAL`, `LIMIT`, `MODE` (active-LOW); `GPB0..4`: `VL53L0X` XSHUT |
| `Wire` | `TCS34725` | `0x29` | Initialized *after* all 5 `VL53L0X` sensors move off `0x29` |
| `Wire` | `5× VL53L0X` | `0x30–0x34` | `0x30=F0`, `0x31=FL+45`, `0x32=FR-45`, `0x33=L+90`, `0x34=R-90` |
| `Wire1` | `MPU6050` | `0x68` | Accepts `WHO_AM_I` `0x68` or `0x75` |

</details>

---

## 4. Firmware Architecture

The firmware is written in modular **C++20** with strict separation between hardware drivers (HAL), persistent calibration/wireless tooling, and autonomous section state machines:

```mermaid
flowchart TD
    MAIN["main.cpp (Setup + 1 ms Cooperative Loop)"] --> COMP["competition.cpp (MODE/START Coordinator & S1→S2→S3 Handoff)"]
    MAIN --> CLI["cli.cpp (Interactive Bench Diagnostic CLI)"]
    MAIN --> WIFI["wifi_serial.cpp (SoftAP + Web UI :80 + TCP :23 + OTA)"]

    COMP --> S1["section_obstacle.cpp (Occupancy Grid + A* + Pure Pursuit)"]
    COMP --> S2["section_maze.cpp (9x4 Explorer + BFS + 4-Clue Solver)"]
    COMP --> S3["section_board.cpp (Magic Square + Hybrid Line/Gyro + Gripper)"]

    S1 & S2 & S3 & CLI --> CAL["cal_nvs.cpp (ESP32 NVS Calibration & Clue Persistence)"]
    S1 & S2 & S3 & CLI --> DRIVE["hal_drive.cpp (TB6612FNG + x4 Encoder ISRs + Watchdog)"]
    S3 & CLI --> GRIP["hal_gripper.cpp (14-bit 50 Hz Slew Servo Controller)"]
    S1 & S2 & S3 & CLI --> SENS["hal_sensors.cpp (5x VL53L0X, MPU6050, TCS34725, QTR-8A)"]
    COMP & CLI --> UI["hal_ui.cpp (MCP23017 Buttons, RGB LED, Battery ADC)"]
    SENS & UI --> I2C["i2c_bus.cpp (Dual-Bus Wire + Wire1 Helpers)"]
```

---

## 5. Autonomous Section Algorithms

### Section 1 — Obstacle Field (`src/section_obstacle.cpp`)
- **Localization:** `50 Hz` differential odometry fused with `MPU6050` yaw (`GYRO_Z_SCALE`) plus boundary wall-snap corrections (`±45 mm` tolerance).
- **Mapping:** `98 × 49` (`25 mm` resolution) log-odds occupancy grid updated from all 5 ToF sensors using physical sensor mounting offsets (`F0`, `FL+45`, `FR-45`, `L+90`, `R-90`), free-space ray carving (`0.45 m`), and hit marking (`0.70 m`).
- **Planning & Control:** Online **A\*** search over inflated obstacles (`95 mm` hard clearance with `70 mm` tight-gap fallback + `180 mm` soft wall-centering cost) tracked via **Pure Pursuit** (`160 mm` lookahead), hysteresis-guarded in-place turns, reactive reverse recovery, and RED doorway alignment (`ALIGN → GATE`) for seamless entry into Section 2.

### Section 2 — `9 × 4` Wall Maze & Clue Extraction (`src/section_maze.cpp`)
- **Exploration:** Maintains a `9 × 4` (`36`-cell) wall graph with visited tracking, dead-end color tagging (`BLUE` / `GREEN` via `TCS34725`), and BFS frontier selection weighted toward the discovered exit cell.
- **Drift Mitigation:**
  - `50 Hz` PID heading hold with integral L/R motor-mismatch auto-learning (`S2_KI_HEADING`) and smooth acceleration ramping (`600 PWM/s`).
  - Lateral side-wall centering (`S2_SIDE_TARGET_MM = 59 mm`) and diagonal `FL/FR` post keepout guards (`74 mm`).
  - Front-wall stopping (`F0 = 48 mm`), pre-turn clearance back-off (`< 46 mm → 52 mm`), `FL/FR` differential front-wall yaw squaring (`SQUARE`), and clearance-aware U-turns (rotates toward whichever side wall has more room).
- **Clue Solving & NVS Persistence:** Once explored, computes the shortest entry-to-exit path via BFS and saves `(blueTiles, greenTiles, rightTurns, leftTurns)` to ESP32 NVS (`cal::saveClues`).

### Section 3 — Nine-Point Board & Pick-and-Place (`src/section_board.cpp`)
- **Magic Square Decoding (`src/cal_nvs.cpp`):** Maps the 4 maze clues onto the `3 × 3` Lo Shu Magic Square (`[6, 1, 8] / [7, 5, 3] / [2, 9, 4]`), identifies the active clan (**Blue Sentinels** → Cylinder vs. **Green Keepers** → Cube), and computes the winning 3-in-a-row target cell `(row, col)`.
- **Hybrid Line + Inertial Navigation:** Layers bounded `QTR-8A` line-centroid PID (`±16°` max heading trim) over gyro heading hold, combined with `CROSS` / `L` / `R` intersection snapping (`±110 mm` acceptance window) and `F0`/`R-90` boundary wall-snaps. Runtime-toggleable between hybrid (`s3mode line`) and pure encoder+gyro (`s3mode enc`).
- **Laser-Assisted Pickup & Placement:** Approaches the selected piece (`50 mm` cube or cylinder) with jaws open (`90°`) at pickup height (`96°`), locks onto the physical object via `F0` ToF distance drop (`55–155 mm`), smoothly closes jaws (`140°` cube / `142°` cylinder), lifts to carry (`85°`), places precisely into the decoded target square, backs clear `90 mm` before stowing (`30°`), and halts squarely inside the `25 × 25 cm` RED `END` zone.

---

## 6. Wireless Debug Console, OTA & Bench CLI

When `cfg::WIFI_DEBUG_ON_BOOT = true` (set `false` for strict radio-off official runs), Crusader - I brings up an onboard SoftAP (`WIFI_POWER_11dBm` to prevent 3.3 V rail brownouts):

- **Wi-Fi SSID:** `Crusader-I` | **Password:** `crusader123`
- **Browser Web Serial Console + `.bin` OTA:** `http://192.168.4.1` (includes quick buttons for `E-STOP`, `run1/2/3`, `s1map`, `s2map`, `s3plan`, `clues`, `diag`, `tof`, `color`, `cal`, and drag-and-drop `.bin` OTA flashing)
- **Wireless PlatformIO Serial Monitor (TCP `:23`):**
  ```bash
  pio device monitor --port socket://192.168.4.1:23
  ```

### Key CLI Commands (`115200` baud USB or Wireless)
| Command | Purpose |
| :--- | :--- |
| `diag` / `i2cscan` | Non-moving hardware self-test table / XSHUT + dual-I²C bus scan (`8/8` devices) |
| `tof [0-4]` / `color` / `imu [cal\|yaw]` | Stream calibrated `VL53L0X`, `TCS34725` RGBC+ratios, or `MPU6050` yaw |
| `line [rc\|adc]` / `linecal` | Stream 8-ch `QTR-8A` centroid & intersections / 5 s white+black sweep to NVS |
| `motor <L%> <R%> [ms]` / `enc [reset]` | Safe timeout-guarded drive test / x4 quadrature encoder counts |
| `grip [open\|cube\|cyl\|deg\|off]` | Smooth 50 Hz jaw servo test (optional `[deg/s]` override) |
| `lift [stow\|carry\|pickup\|deg\|off]` | Smooth 50 Hz lift servo test (optional `[deg/s]` override) |
| `cal [reset]` / `clues [B G R L\|clear]` | Official gyro+white NVS calibration / inspect or inject Section 2 clues |
| `run1` / `run2` / `run3 [cross]` | Launch Section 1, 2, or 3 standalone from CLI |
| `s1map` / `s2map` / `s3plan` | Print ASCII occupancy grid + A\* path, `9 × 4` maze map, or decoded board plan |
| `picktest <cube\|cyl> [dist_mm]` | Standalone gripper pickup + carry + release bench test |
| `s3mode [line\|enc]` / `s` | Toggle Section 3 hybrid line-follow mode / instant mid-run E-STOP |

---

## 7. Repository Structure

```text
.
├── platformio.ini             # ESP32-S3 N16R8 build config (USB & espota environments)
├── BENCH_TEST.md              # Step-by-step hardware bring-up & calibration checklist
├── include/
│   ├── pins.h                 # Complete GPIO map, I2C addresses & restricted-pin static_asserts
│   ├── robot_settings.h       # Bench-calibrated kinematics, PID gains, servo angles & thresholds
│   ├── i2c_bus.h              # Dual-bus Wire + Wire1 transaction wrappers
│   ├── hal_drive.h            # TB6612FNG PWM driver, watchdog & x4 quadrature encoders
│   ├── hal_gripper.h          # 14-bit 50 Hz frame-synced slew servo controller
│   ├── hal_sensors.h          # 5x VL53L0X, MPU6050, TCS34725, and QTR-8A interfaces
│   ├── hal_ui.h               # MCP23017 debounced buttons, RGB LED & battery voltage monitor
│   ├── cal_nvs.h              # NVS calibration, clue storage & Section 3 magic-square solver
│   ├── wifi_serial.h          # DualStream (USB + TCP :23 + HTTP :80 + ArduinoOTA)
│   ├── cli.h                  # Interactive bench diagnostic CLI
│   ├── competition.h          # Mode coordinator (FULL/S1/S2/S3) & section handoffs
│   ├── section_obstacle.h     # Section 1 obstacle-field controller
│   ├── section_maze.h         # Section 2 maze explorer & clue extractor
│   └── section_board.h        # Section 3 game-board pick-and-place controller
└── src/
    ├── main.cpp               # Safe-boot sequence, subsystem init & cooperative loop
    ├── i2c_bus.cpp
    ├── hal_drive.cpp
    ├── hal_gripper.cpp
    ├── hal_sensors.cpp
    ├── hal_ui.cpp
    ├── cal_nvs.cpp
    ├── wifi_serial.cpp
    ├── cli.cpp
    ├── competition.cpp
    ├── section_obstacle.cpp
    ├── section_maze.cpp
    └── section_board.cpp
```

---

## 8. Build, Flash & Calibration Guide

### Prerequisites
- [PlatformIO Core / IDE](https://platformio.org/) (`espressif32@8.0.0`, `pololu/VL53L0X@1.3.1` installed automatically).
- Connect ESP32-S3 via the **`UART` USB-C port** (`ARDUINO_USB_CDC_ON_BOOT=0`).

### Build & Flash (USB)
```bash
pio run                    # Compile firmware (0 warnings with -Wall -Wextra)
pio run -t upload          # Flash over USB UART
pio device monitor         # Open 115200 baud serial monitor
```

### Build & Flash (Wireless OTA)
Connect your PC to Wi-Fi **`Crusader-I`** (`crusader123`), then either:
```bash
pio run -e crusader_ota -t upload
```
or upload `.pio/build/crusader/firmware.bin` via the **OTA Flash .bin** button at `http://192.168.4.1`.

### Bench Verification & Official Calibration
1. Follow [`BENCH_TEST.md`](BENCH_TEST.md) to verify all 8 I²C devices, motor/encoder polarity, servo limits, and battery divider scaling.
2. Place the robot stationary on a white arena surface and press **`CAL`** (or run `cal` in CLI) to store MPU6050 gyro Z-bias and TCS34725 white-balance references in NVS.
3. Run `linecal` and sweep the `QTR-8A` bar across white floor and black grid tape for 5 seconds to store per-channel thresholds in NVS.

---

## 9. Engineering Highlights & Competition Lessons

Transitioning from **Phase 1 (simulation)** to **Phase 2 (physical hardware)** surfaced several real-world robotics challenges that shaped the final design:

- **Resilient Dual-I²C Redesign:** After a `TCA9548A` multiplexer hardware failure, all 5× `VL53L0X` sensors were moved onto `Wire` with deterministic `MCP23017` `GPB0–GPB4` XSHUT boot addressing (`0x30–0x34`), while isolating the `MPU6050` on `Wire1` (`GPIO 19/20`).
- **Real-World Sensor Calibration:** Accommodated clone `MPU6050` silicon (`WHO_AM_I = 0x75`), tuned `TCS34725` normalized chromaticity ratios for glossy arena emerald-green tiles, and swapped a malfunctioning reflectance array for a `Pololu QTR-8A` with per-channel NVS bounds.
- **Surface-Specific Motion Control:** Separate PWM stiction floors and ramp profiles were tuned for rigifoam (Section 1) vs. paper/vinyl (Sections 2 & 3), alongside `FL/FR` wall squaring and integral heading trim to suppress accumulated drift.
- **Mechanical Fastening Matters as Much as Firmware:** On competition day, after all three autonomous sections were verified in testing, loosened N20 motor mounting nuts allowed motor torque to twist the brackets during Section 1, causing obstacle drift and wheel binding on subsequent attempts. Key takeaway for future builds: always lock motor mounts with **nyloc nuts / blue threadlocker**, use **flat-sided gearbox U-clamps**, and run a physical wheel-play check before every attempt.

---

**Team Blitzkrieg** — *Crusader - I | PeraBots 2026 University Category Final*
