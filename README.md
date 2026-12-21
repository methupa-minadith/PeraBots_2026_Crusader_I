# Crusader - I — PeraBots 2026 University Category

![Team](https://img.shields.io/badge/Team-Blitzkrieg-1F6FEB?style=flat-square)
![Phase 1](https://img.shields.io/badge/Phase%201-Python%20Simulation-3776AB?style=flat-square&logo=python&logoColor=white)
![Phase 2](https://img.shields.io/badge/Phase%202-ESP32--S3%20C%2B%2B20-007ACC?style=flat-square&logo=espressif&logoColor=white)
![CAD](https://img.shields.io/badge/CAD-3D%20Print%20%26%20Laser%20Cut-E34F26?style=flat-square)
![Event](https://img.shields.io/badge/Competition-PeraBots%202026%20Final-2EA043?style=flat-square)

Complete software, electronics, and mechanical CAD repository for **Crusader - I**, an autonomous mobile robot engineered by **Team Blitzkrieg** for the **PeraBots 2026 University Category** robotics competition — spanning **Phase 1 (Simulation)**, **Phase 2 (Physical Robot & Embedded Firmware)**, and **custom 3D-print / laser-cut CAD designs**.

<p align="center">
  <img src="images/crusader_robot.jpg" alt="Crusader - I Physical Robot" width="48%" />
  &nbsp;
  <img src="images/crusader_cad.png" alt="Crusader - I SolidWorks CAD / Simulation" width="48%" />
</p>
<p align="center">
  <em>Left: Crusader - I (Physical Build) &nbsp;|&nbsp; Right: SolidWorks CAD / Webots Simulation</em>
</p>

---

## Repository Navigation

| Folder | Phase | Stack | Summary |
| :--- | :--- | :--- | :--- |
| **[`phase1/`](./phase1)** | **Phase 1 — Simulation Round** | Python | Autonomous navigation, occupancy-grid A\* + Pure Pursuit, `9 × 4` maze exploration & BFS solver, and Section 3 board strategy validated in simulation |
| **[`phase2/`](./phase2)** | **Phase 2 — Physical Final** | C++20 / PlatformIO / ESP32-S3 | Full embedded firmware, custom hardware architecture, sensor fusion, 2-DOF gripper control, NVS calibration, and wireless Web Serial + OTA console |
| **[`cad/`](./cad)** | **Mechanical CAD Files** | STL / DXF / STEP | Custom 3D-printed 2-DOF gripper linkage & sensor/motor mounts, plus laser-cut acrylic chassis decks engineered to fit inside the `200 × 200 × 200 mm` envelope |

---

## The Challenge

Competitors design a **100% autonomous robot** (`≤ 200 × 200 × 200 mm` starting envelope) to complete a three-section `2.44 × 3.66 m` arena in a single continuous run:

```mermaid
flowchart LR
    S1["Section 1: Obstacle Field<br/>(2.44 × 1.22 m)<br/>Occupancy Grid + A* + Pure Pursuit"]
    S2["Section 2: 9×4 Wall Maze<br/>Frontier Exploration + BFS<br/>Extract 4 Clues (B, G, R, L)"]
    S3["Section 3: Nine-Point Board<br/>Decode 3×3 Magic Square<br/>Pick-and-Place 50 mm Piece → END"]
    S1 --> S2 --> S3
```

1. **Section 1 — Obstacle Field:** Navigate a field of `100 mm` cube obstacles from the RED start square to the narrow transition doorway using onboard sensing and real-time path replanning.
2. **Section 2 — Wall Maze & Clue Extraction:** Explore a `9 × 4` (`250 mm` cell pitch) maze, detect colored dead-end floor tiles (`Blue` / `Green`), compute the shortest entry-to-exit path, and extract 4 clues: blue tile count (`B`), green tile count (`G`), right turns (`R`), and left turns (`L`).
3. **Section 3 — Nine-Point Game Board & Manipulation:** Decode the 4 clues onto a `3 × 3` Lo Shu Magic Square (`[6, 1, 8] / [7, 5, 3] / [2, 9, 4]`), determine the target game piece (**Green Cube** or **Blue Cylinder**, `50 mm`) and winning cell, pick up and place the piece accurately, and finish inside the RED `END` zone.

---

## From Simulation (Phase 1) to Hardware (Phase 2)

| Subsystem | Phase 1 (Simulation) | Phase 2 (Physical Robot — Crusader - I) |
| :--- | :--- | :--- |
| **Compute & Language** | Python simulation controllers | **ESP32-S3-DevKitC-1 N16R8**, modular **C++20** (PlatformIO) |
| **Obstacle Avoidance (S1)** | 2D occupancy grid + A\* + Pure Pursuit (`nav_s1.py`) | Ported `25 mm` (`98 × 49`) log-odds grid updated at `50 Hz` by **5× `VL53L0X` ToF** sensors (`F0`, `FL+45°`, `FR-45°`, `L+90°`, `R-90°`) |
| **Maze Mapping & Control (S2)** | `9 × 4` wall graph + BFS shortest path (`maze_map.py`, `motion.py`) | Added `MPU6050` yaw fusion, `FL/FR` front-wall yaw squaring, lateral centering, `TCS34725` white-balanced color detection & **NVS clue persistence** |
| **Grid Navigation & Gripper (S3)** | Magic-square solver & board sequencing | Hybrid **`Pololu QTR-8A`** line-centroid PID + gyro/encoder odometry + `F0` laser-assisted pickup with **14-bit `50 Hz` slew-limited `MG995`/`MG90S`** 2-DOF arm |
| **Debugging & Field Tooling** | Simulation telemetry | Built-in **Wi-Fi SoftAP** (`192.168.4.1`) Web Serial Console, TCP `:23` monitor, browser/PlatformIO **OTA**, ASCII maps, and physical `MODE`/`CAL`/`START` UI |

---

## Hardware Snapshot (Crusader - I)

- **MCU:** `ESP32-S3-DevKitC-1 N16R8` (240 MHz dual-core, 16 MB Flash, 8 MB PSRAM)
- **Power:** `3S LiPo` (`11.1 V`) → 3 isolated DC-DC bucks (`6.0 V` motors, `5.0 V` servos, `5.0 V` logic) + `GPIO 9` battery monitor
- **Drive:** `TB6612FNG` (`20 kHz` PWM) + `2× 6 V 200 RPM` N20 gearmotors with x4 magnetic quadrature encoders (`10.586 counts/mm`)
- **Manipulation:** 2-DOF parallel four-bar gripper (`MG995` lift + `MG90S` jaw, `100 g` payload, stows inside `200 mm` cube)
- **Sensors (Dual I²C + ADC):**
  - `Wire`: `MCP23017` (`0x20`, UI + XSHUT), `5× VL53L0X` (`0x30–0x34`), `TCS34725` (`0x29`)
  - `Wire1`: Isolated `MPU6050` IMU (`0x68`)
  - Analog ADC: `Pololu QTR-8A` 8-channel reflectance array

For full pinouts, build/flash instructions, calibration workflows, and engineering reflections, see **[`phase2/README.md`](./phase2/README.md)**.

---

## Mechanical Design & CAD (`cad/`)

All custom structural and manipulation parts for **Crusader - I** are included under [`cad/`](./cad):

- **`cad/3d_print/`** — Ready-to-slice `.stl` / `.3mf` parts (geared parallel four-bar gripper linkage, dropped rubber-padded jaws, servo mounts, ToF & sensor brackets).
- **`cad/laser_cut/`** — `.dxf` / `.svg` 2D cutting profiles (4 mm acrylic chassis decks and structural plates).
- **`cad/step/`** *(optional)* — Universal `.step` files for editing or inspecting the full assembly in Fusion 360, SolidWorks, Onshape, or FreeCAD.

---

## Quick Links

- **[Phase 1 — Simulation Code & Docs](./phase1)**
- **[Phase 2 — Hardware Specs, Firmware Architecture & Build Guide](./phase2/README.md)**
- **[Phase 2 — Bench Bring-Up & Calibration Checklist](./phase2/BENCH_TEST.md)**
- **[Mechanical CAD — 3D Print & Laser-Cut Files](./cad)**

---

**Team Blitzkrieg** — *Crusader - I | PeraBots 2026*
