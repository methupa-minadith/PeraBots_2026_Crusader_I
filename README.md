# PeraBots 2026 – University Category, Phase 1 (Webots)

Autonomous controller for a two-wheeled differential-drive robot that completes both
sections of the PeraBots 2026 Phase 1 simulation challenge in **Webots R2025a**:

1. **Section 1 – Obstacle field:** drive from the start zone through a field of 10 cm
   cubes to the transition gap, without knowing the cube layout in advance.
2. **Section 2 – Maze:** explore a 9 × 4 maze, count the blue and green dead-end tiles,
   drive to the red end cell, and light the LED of the majority colour.

> **Team:** _[team name]_ · **Members:** _[names]_ · **Contact:** _[email]_
> **Organiser:** EEES, Department of Electrical & Electronic Engineering, University of Peradeniya

---

## Table of contents

1. [Challenge summary](#1-challenge-summary)
2. [Repository layout](#2-repository-layout)
3. [Running the project](#3-running-the-project)
4. [The robot and its sensors](#4-the-robot-and-its-sensors)
5. [Software architecture](#5-software-architecture)
6. [Section 1 – obstacle navigation (`nav_s1.py`)](#6-section-1--obstacle-navigation-nav_s1py)
7. [Section 2 – maze (`maze_map.py`, `motion.py`)](#7-section-2--maze-maze_mappy-motionpy)
8. [Floor colour detection and the section handoff](#8-floor-colour-detection-and-the-section-handoff)
9. [Rule compliance](#9-rule-compliance)
10. [Testing and results](#10-testing-and-results)
11. [Tuning parameters](#11-tuning-parameters)
12. [Known limitations](#12-known-limitations)
13. [Troubleshooting](#13-troubleshooting)
14. [Possible improvements](#14-possible-improvements)

---

## 1. Challenge summary

| Item | Value |
|---|---|
| Simulator | Webots **R2025a** |
| Language | Python 3 (standard library only – no numpy) |
| Section 1 floor | 2.44 m × 1.22 m, 25 cm × 25 cm start zone (bottom-right) |
| Obstacles | Fixed 10 cm cubes, minimum clear passage 25 cm along intended routes |
| Transition | 23.8 cm opening in the top wall (top-left), leading to a red-tiled entry chamber |
| Section 2 maze | 9 × 4 = 36 cells, 25 cm pitch (wall centre to wall centre), walls ≈ 1.2 cm → clear cell ≈ 23.8 cm |
| Coloured tiles | Blue / green tiles at some dead ends (number and positions unknown in advance) |
| Goal | Find the colours, identify the **majority**, reach the **red end cell** with the whole body inside, light `led_blue` or `led_green` within 3 s and stop |
| Attempt termination | 15 s without meaningful progress, or the whole body outside the track for more than 2 s |
| Scoring (Section 1) | success, time, distance / path efficiency, collisions |
| Scoring (Section 2) | exploration, time, distance, collisions, tile detection, majority colour, end-cell arrival, correct LED in time |

The official evaluation uses the **same locked `Arena` and `Obstacles` structure and
dimensions**, but a **different cube layout** and a **different maze wall / tile
configuration**. Nothing in this repository relies on a particular layout.

---

## 2. Repository layout

```
PeraBots_UC/
├── worlds/
│   └── Arena.wbt                     # development world (provided, sensors added to the robot)
├── protos/
│   ├── Arena.proto                   # locked – unmodified
│   ├── Obstacles.proto               # locked – unmodified
│   └── TwoWheelRobot.proto           # base robot + team sensors as the extensionSlot default
└── controllers/
    └── main_controller/
        ├── main_controller.py        # entry point: state machine, camera floor classifier, LEDs
        ├── nav_s1.py                 # Section 1 navigator (odometry, map, A*, pure pursuit)
        ├── motion.py                 # Section 2 blocking motion primitives (cell driving, turning)
        └── maze_map.py               # Section 2 maze model, exploration and shortest-path planning
```

The file and folder names `TwoWheelRobot.proto`, `controllers/main_controller/` and
`main_controller.py` are required by the competition and must not be renamed or moved.
All helper modules live inside `controllers/main_controller/`.

---

## 3. Running the project

1. Install **Webots R2025a**.
2. Open `worlds/Arena.wbt`.
3. Press **Run**. The robot starts in the Section 1 start zone, drives to the gap, enters the
   maze, explores it, drives to the end cell and lights the LED of the majority colour.

The console prints useful diagnostics:

```
start yaw = 3.140 rad (expected about +-3.14 when facing -x)
floor -> RED  rgb=(...)                     # printed only when the floor class changes
Transitioning to Section 2: Maze Exploration
cell (0, 0) floor=DARK -> EXPLORE ['F']     # one line per maze cell: position, floor, status, actions
End cell reached. blue=2 green=3 majority=GREEN
```

**Do not** edit the locked `Arena` / `Obstacles` nodes or their proto files.

---

## 4. The robot and its sensors

The robot is the provided `TwoWheelRobot` (chassis, wheels, motors, physics and LEDs are locked).
Team sensors are attached through the PROTO's `extensionSlot`.

### Geometry (metres, robot frame: x forward, y left)

| Quantity | Value |
|---|---|
| Wheel radius | 0.02 |
| Wheel separation (axle length) | 0.064 (wheels at y = ±0.032) |
| Axle position | 0.01 m **ahead** of the robot origin |
| Chassis | 0.08 × 0.05 × 0.03 |
| Max wheel speed used | 6.0 rad/s (≈ 0.12 m/s) |

### Devices

| Device name | Type | Position (x, y) | Ray direction | Purpose |
|---|---|---|---|---|
| `distance_sensor_1` | DistanceSensor | (0.04, 0) | 0° (front) | front distance |
| `distance_sensor_2` | DistanceSensor | (0.02, −0.03) | −90° (right) | right wall |
| `distance_sensor_3` | DistanceSensor | (0.04, −0.03) | −45° (right-front) | right-front obstacles |
| `distance_sensor_4` | DistanceSensor | (0.02, +0.03) | +90° (left) | left wall |
| `distance_sensor_5` | DistanceSensor | (0.04, +0.03) | +45° (left-front) | left-front obstacles |
| `camera` | Camera | (0, 0, 0.025), pointing **down** | – | floor colour only |
| `imu` | InertialUnit | origin | – | absolute yaw |
| `left_wheel_sensor`, `right_wheel_sensor` | PositionSensor | wheels | – | wheel odometry |
| `led_blue`, `led_green` | LED | on the robot top | – | majority-colour indication (required) |

* Distance sensors use a lookup table where **raw = 2000 × distance in metres**, saturating at
  **1000 (0.5 m)**. Raw 180 ≈ 9 cm from the sensor.
* A robot centred in a maze cell reads ≈ **178** on the side sensors (23.8 cm clear width) and
  ≈ **158** when stopped in front of a wall.
* Only permitted devices are used (no GPS, Emitter or Receiver; supervisor is disabled).

### Why the sensors are in `TwoWheelRobot.proto`

The organisers evaluate the submitted `TwoWheelRobot.proto` and `controllers/main_controller/` in
their own world, so the sensors must come from the PROTO and not only from the development world.
They are provided as the **default value of the `extensionSlot` field**. If a world sets its own
`extensionSlot`, that value replaces the default – so a world file must not contain
`extensionSlot []` (an empty list), otherwise the controller starts without sensors and fails with
`Device "distance_sensor_1" was not found`.

---

## 5. Software architecture

`main_controller.py` runs a three-state machine:

```mermaid
stateDiagram-v2
    [*] --> OBSTACLE_AVOIDANCE
    OBSTACLE_AVOIDANCE --> MAZE_EXPLORE: dark floor + near gate + walls both sides\n(or y > 1.34 fallback)
    MAZE_EXPLORE --> END_CELL: plan_next() returns ARRIVED (or NO_END)
    END_CELL --> END_CELL: motors stopped, majority LED lit
```

| State | Module | What happens |
|---|---|---|
| `OBSTACLE_AVOIDANCE` | `nav_s1.ObstacleNavigator` | non-blocking; called once per simulation step. Starts with a short start-up localisation (`LOCALISE`), then plans and drives |
| `MAZE_EXPLORE` | `maze_map.MazeMap` + `motion.Motion` | blocking; the robot is stationary and centred in a cell, observes, plans, runs the actions |
| `END_CELL` | `main_controller.py` | stop motors and light the LED for the majority colour |

The camera is read every step and classified into `WHITE / DARK / RED / BLUE / GREEN`.
The classification drives both the section handoff and the maze tile detection.

---

## 6. Section 1 – obstacle navigation (`nav_s1.py`)

The robot builds an occupancy map from its five distance sensors, plans a path with A\* and follows it
with pure pursuit. A reactive safety layer sits on top of the plan.

```mermaid
flowchart LR
    S[sensors + encoders + IMU] --> O[odometry]
    O --> W[wall correction]
    W --> M[occupancy map update]
    M --> F{state}
    F -->|LOCALISE| LO[measure start position<br/>from the two nearest walls]
    F -->|PLAN| P[A* + smoothing]
    F -->|FOLLOW| C[pure pursuit]
    F -->|SCAN| R[360° spin]
    F -->|ALIGN / GATE| G[face north, drive through gap]
    P --> C
    C --> SAFE[safety layer]
    R --> OUT[wheel speeds]
    LO --> OUT
    G --> OUT
    SAFE --> OUT
```

### 6.1 Frame and fixed facts

* **World frame = arena frame:** x along the 2.44 m side (0 at the left wall), y along the 1.22 m side.
* **Heading** is the InertialUnit yaw (0 = +x, π/2 = +y). The robot starts facing −x (yaw ≈ π).
* Only rulebook-fixed facts are used: field size, the start zone in the bottom-right corner (next to the right and bottom walls),
  the wall positions and the gap position (`GATE_CX = 0.22` in the top wall). `START_XY = (2.33, 0.15)` is only an initial guess
  that the start-up localisation replaces. **No obstacle positions are used.**
* The navigator moves through these states: `LOCALISE → PLAN → FOLLOW → ALIGN → GATE`, with `SCAN` as a recovery state.

### 6.2 Start-up localisation (`LOCALISE` state)

`START_XY` is only a guess of where the robot was placed, so before planning anything the robot measures its own position
from the two walls beside the start zone:

1. **Phase 0 – x coordinate.** Rotate in place to face +x (yaw 0, the right wall). Collect 12 front-sensor readings, take
   the median `t` and compute the axle x as `RIGHT_WALL_X − (F_AHEAD + t)·cos(yaw)`.
   `F_AHEAD = 0.03 m` is how far the front sensor sits ahead of the axle. The result is accepted only if the wall was really
   seen (reading below the saturation value) and the x lies inside the start zone's range (about 2.16–2.434 m); otherwise the old estimate is kept.
2. **Phase 1 – y coordinate.** Rotate to face −y (yaw −π/2, the bottom wall) and repeat:
   `BOTTOM_WALL_Y − (F_AHEAD + t)·sin(yaw)`, accepted if it lies between 0.006 and 0.28 m.
3. The pose is set (the robot origin is recomputed from the axle), the progress watchdog is reset and the state changes to `PLAN`.

Details:

* The robot spins about its axle midpoint, so the axle position does not move while it rotates.
* Map updates and the wall correction are **disabled during `LOCALISE`**, so no phantom obstacles are mapped from the guessed pose.
* It works from any starting heading, because the IMU yaw is absolute: the robot first rotates to face the right wall.
* It costs roughly 1.5–3.5 s of run time, depending on the initial heading.

### 6.3 Odometry

* The starting position comes from the `LOCALISE` state (section 6.2).
* Distance from the wheel encoders: `ds = R·(Δφ_left + Δφ_right)/2`.
* Heading taken directly from the IMU (no gyro-style integration), position advanced along the mean heading.
* The tracked point is the **axle midpoint** (0.01 m ahead of the origin); the robot origin is recomputed from it,
  because the sensor poses are defined relative to the origin.
* **Wall correction:** when a sensor ray hits a boundary wall almost head-on (within ~20° of perpendicular) and
  the range agrees with the wall position within 3 cm, the position is nudged by 8 % of the error. This slowly removes
  drift near walls; anything larger than 3 cm is ignored, so cubes next to a wall cannot cause a large false correction.

### 6.4 Occupancy grid

* 98 × 49 grid, **2.5 cm** cells.
* Each cell has a log-odds style score: a ray **hit adds 2.0** (cap 4), a ray **passing through subtracts 0.2** (floor −2).
  A cell becomes *occupied* at ≥ 1.0 and *free again* below 0.5 (hysteresis), so one reading marks an obstacle immediately
  but stale marks fade only after several free passes.
* Rays with no hit mark free space up to 0.40 m.
* Boundary walls are pre-marked as permanent cells from their known positions; the gap is left open.
* **Inflation is maintained incrementally** when a cell flips between free and occupied:
  * `hard` – per-cell count of occupied cells within **6 cm** (> 0 ⇒ the robot centre is forbidden there);
  * `soft` – per-cell penalty `100·(1 − d/0.13)²` that makes paths prefer open space.

### 6.5 Planning

* **A\*** on the 8-connected grid. Step cost = distance × (1 + 2.5 · soft/100). Unknown cells are treated as free
  (optimistic planning), so the robot heads for the goal and corrects itself as obstacles are discovered.
* **Strict mode** forbids any cell with `hard > 0` except non-occupied cells within 3 cells of the robot (so it can leave
  a too-close spot). If strict planning fails, a **relaxed mode** blocks only truly occupied cells.
* **Goal:** a strip of cells just below the gap (x within ±4.5 cm of 0.22, y between 1.00 and 1.06).
* **Smoothing:** greedy line-of-sight shortcuts. A shortcut is accepted only if it is clear and never passes closer to
  obstacles than the worst point of the path segment it replaces.
* **Replanning** happens when the path becomes blocked, when the robot ends up inside an inflated zone (at most every 0.5 s),
  or when there is no path. Replans are rate-limited to one per 0.15 s.

### 6.6 Path following

* **Pure pursuit** with a 10 cm look-ahead. `v = cruise·cos²(e)`, `w = 3·e` (clamped to ±2.5 rad/s), with hysteresis
  (turn in place above 0.75 rad of heading error, resume driving below 0.35 rad).
* If the space is too tight to spin (any side clearance under 5 cm with the front clear), the robot **creeps forward
  while turning** instead.
* Wheel speeds are scaled together if either exceeds 6 rad/s and the change per step is limited to 0.7 rad/s.

### 6.7 Safety layer

Runs on every drive command, independent of the map:

* speed cap from the front distance and from the smallest side/diagonal clearance;
* if the front reading is below 4.5 cm, stop and turn toward the more open diagonal;
* gentle steering away from close diagonal / side obstacles (stronger below 4 cm).

### 6.8 Recovery

| Trigger | Response |
|---|---|
| Planning fails | 360° scan; after two failures in a row, also **forget** all non-boundary obstacles |
| Moved < 5 cm and turned < 0.5 rad for 4 s | 360° scan (every second occurrence also forgets the map) |
| ≥ 12 replans within 5 s ("dithering") | 360° scan |
| Scan takes longer than 7 s | abort the scan and replan |

### 6.9 Through the gap

1. **ALIGN** – rotate in place until the yaw is within 0.04 rad of north (π/2).
2. **GATE** – drive north at 3 rad/s wheel speed with heading hold. The lateral error comes from the two side sensors
   when both walls of the opening are visible (sum of readings 300–420 raw), otherwise from odometry. The heading target is
   π/2 plus a small lateral correction (±0.25 rad).
3. `main_controller.py` detects the dark maze floor and hands over to Section 2.

---

## 7. Section 2 – maze (`maze_map.py`, `motion.py`)

### 7.1 Coordinates

A cell is `(col, row)`, `col = 0..8` (left → right), `row = 0..3` with row 0 being the row the robot enters from.
Compass directions in the maze frame: `NORTH = row + 1`, `EAST = col + 1`, `SOUTH = row − 1`, `WEST = col − 1`.
The robot starts at cell `(0, 0)` facing NORTH. The outer boundary walls are known; interior walls are discovered.

### 7.2 `MazeMap`

* `observe(front, left, right, floor)` records the three walls relative to the robot (a wall is present when the raw
  reading is below **300**, ≈ 15 cm) and the floor colour. A newer reading overrides an older one. Walls are stored on both
  sides of an edge.
* Blue / green tiles are stored per cell; a **red tile that is not the start cell** is recorded as the end cell
  (the red tile at the entrance belongs to the transition zone).
* `plan_next()` returns `(status, actions)`:

| Status | Meaning |
|---|---|
| `EXPLORE` | go to the chosen unvisited frontier cell |
| `GOTO_END` | everything is explored; shortest path to the red cell |
| `ARRIVED` | already on the end cell |
| `NO_END` | whole maze explored but no red cell was seen (fallback) |

* **Frontier exploration:** a breadth-first search over known-open edges finds all reachable unvisited cells (unvisited cells are
  reached but not expanded, because their other edges are unknown). The target is the cell with the lowest
  `distance + 0.5 × Manhattan distance to the end cell` once the end cell is known, so exploration tends to finish near it.
* **Majority:** `majority()` compares the blue and green counts and returns `BLUE`, `GREEN` or `None` on a tie (no LED in a tie).
* Actions are `L`, `R`, `B` (turn 90° left / 90° right / 180°) and `F` (one cell forward). After each action the pose is updated with `apply()`.

### 7.3 `Motion` (blocking primitives)

| Primitive | Behaviour |
|---|---|
| `drive_cell()` | Drive exactly one cell (0.25 m). Distance from the wheel encoders, but once the wall at the far end of the target cell is in range, the **front sensor takes over** so odometry error does not accumulate. Lateral error from the side walls (centring) plus IMU heading hold; speed ramps down near the target; stops within 2 mm. |
| `turn()` | Turn to an **absolute** heading (reference yaw − heading index · 90°) so turn errors never accumulate. |
| `square_to_front_wall()` | After arriving, if a flat wall is ahead and the robot is laterally centred, rotate until both front-diagonal sensors read the same. This removes heading drift and updates the reference yaw. It is abandoned if it would change the reference by more than ~8°. |
| `enter_maze()` | Called when the dark floor is detected. Rotates to the north reference yaw (`NORTH_YAW = π/2`) and drives half a cell to the centre of the first cell using side-wall centring. |

All primitives run their own `robot.step()` loop and raise `SimulationEnded` if the simulation is closed.

### 7.4 End of the run

When `plan_next()` returns `ARRIVED` (or `NO_END`), the controller stops the motors and lights `led_blue` or `led_green`
according to the majority colour, immediately (well inside the 3 s requirement).

---

## 8. Floor colour detection and the section handoff

`read_floor_rgb()` averages the RGB values over the central half of the downward-facing camera image;
`classify_floor()` then applies simple thresholds:

| Class | Rule |
|---|---|
| WHITE | min(r, g, b) > 150 |
| RED | r > 60 and r > 2·max(g, b) |
| BLUE | b > 40 and b > 2·max(r, g) |
| GREEN | g > 40 and g > 2·max(r, b) |
| DARK | max(r, g, b) < 90 |

**Handoff to Section 2** requires all of:

* the floor is DARK for **5 consecutive** frames,
* the navigator reports it is near the gate (y > 1.0, x within 15 cm of the gap),
* both side distance sensors read below 300 raw (walls on both sides).

As a fallback, the navigator reports `gate_passed()` once the robot has driven past y = 1.34, so a camera misclassification cannot
leave the robot stuck in the entry chamber.

---

## 9. Rule compliance

* Locked `Arena` and `Obstacles` nodes and proto files are **unmodified**; the base robot's chassis, wheels, motors, physics and LEDs are unchanged.
* Only permitted devices are used; **no GPS, Emitter or Receiver**; supervisor is off.
* `led_blue` and `led_green` are used only for the majority-colour indication.
* **No hard-coded layout:** no obstacle positions, maze walls, tile positions or routes. The code uses only fixed arena facts
  stated in the rulebook (field size, start zone, gap position, maze dimensions and the known outer boundary).
* Fully autonomous; no external commands.
* Required names preserved: `TwoWheelRobot.proto`, `controllers/main_controller/`, `main_controller.py`.
  Helper modules are inside `controllers/main_controller/`.

---

## 10. Testing and results

**In Webots:** the provided development world runs end to end (Section 1 → maze → end cell → correct LED).

**Additional offline testing (2D stand-in).** Webots was not available for batch testing, so a lightweight 2D simulator was
written (same sensor poses and lookup table, real arena geometry, first-order wheel dynamics, collision blocking). It is **not**
Webots physics, so treat the numbers as a sanity check rather than a guarantee:

| Test | Result |
|---|---|
| Development layout (Section 1) | ≈ 31 s, 0 collisions |
| Random layouts, 43 cubes, 2–3 % wheel-scale error | all passed, 0 collisions |
| Denser random layouts (70 cubes) | almost all passed; rare failures in extremely tight pockets |
| Whole course through the real `main_controller.py` | ≈ 269 s simulated, 0 contacts, 2 blue / 3 green → green LED, body inside the end cell |
| Start pose changes (±5 cm in x, −8 / +6 cm in y, headings ±60°, facing north / east / south), with `LOCALISE` | all 11 variants passed, 33.6–36.3 s, 0 collisions |
| Start-up localisation accuracy (9 start poses) | position error under 1 mm in the stand-in (its sensors have no noise), done 1.5–3.4 s after the start |
| Same start poses without `LOCALISE` | also passed (31–32 s), so `LOCALISE` is a safety margin that costs about 3–4 s |

**Layout validity.** Layouts used for testing keep a ≥ 24 cm passage from the start to the gap, as the rulebook guarantees.
Layouts with narrower gaps (e.g. 4–12 cm) cannot be driven by a robot that is 7.4 cm wide and are not representative.

---

## 11. Tuning parameters

### `nav_s1.py`

| Parameter | Default | Effect |
|---|---|---|
| `CRUISE_WHEEL` | 5.0 rad/s | open-field speed (cap `MAX_WHEEL = 6.0`) |
| `GATE_WHEEL` | 3.0 rad/s | speed through the gap |
| `HARD_R` | 0.06 m | forbidden distance from obstacles (larger = safer, narrower passages may close) |
| `SOFT_R`, `SOFT_W` | 0.13 m, 2.5 | how strongly paths prefer open space |
| `RES` | 0.025 m | grid resolution |
| `LOOKAHEAD` | 0.10 m | pure-pursuit look-ahead (larger = smoother but cuts corners) |
| `K_W`, `W_MAX` | 3.0, 2.5 | heading gain and turn-rate limit |
| `TURN_IN`, `TURN_OUT` | 0.75, 0.35 rad | turn-in-place hysteresis |
| `HIT_INC`, `FREE_DEC` | 2.0, 0.2 | map confidence behaviour |
| `WALL_SNAP_TOL`, `WALL_SNAP_ALPHA` | 0.03 m, 0.08 | wall-based position correction |
| `START_XY` | (2.33, 0.15) | initial position guess, and the fallback if localisation does not see a wall |
| `ZONE` | 0.25 m | start-zone width, used to validate the localisation result |
| `RIGHT_WALL_X`, `BOTTOM_WALL_Y` | 2.434, 0.006 m | inner faces of the walls used by `LOCALISE` |
| `F_AHEAD` | 0.03 m | front sensor offset ahead of the axle |

### `motion.py`

| Parameter | Default | Effect |
|---|---|---|
| `CRUISE_WHEEL_SPEED` | 4.0 rad/s | maze driving speed |
| `WALL_RAW` / `FRONT_USE_RAW` | 300 / 400 | wall-present threshold / switch to front-sensor distance |
| `K_HEADING`, `K_LATERAL` | 4.0, 10.0 | heading and lateral centring gains |
| `K_TURN`, `MAX_TURN_RATE` | 4.0, 2.5 | in-place turning |
| `SQUARE_*`, `MAX_SQUARE_CHANGE` | – | squaring tolerance and its safety limits |

### `main_controller.py`

`ENTRANCE_CONFIRM_STEPS = 5`, `MAZE_WALL_GAP = 300`, and the floor-classification thresholds in `classify_floor()`.

---

## 12. Known limitations

* The navigator relies on the IMU yaw being **absolute** (the console prints the start yaw as a check).
* The start position is measured from the right and bottom walls, so it assumes the robot starts inside the start zone in the
  bottom-right corner. If no wall is seen or the result is implausible, the navigator falls back to `START_XY`.
* `LOCALISE` rotates the robot in place near the right wall. In the dev pose the rear corners clear that wall by about 4 cm, and
  by under 1 cm if the robot starts 5 cm closer to it, so a start pressed against the right wall could touch it.
* Each distance sensor is a **single ray**, so thin or low obstacles between rays can be noticed late.
* There are **no rear sensors**: Section 1 never reverses blindly, it rotates or creeps.
* Odometry drift in the open field is only corrected near boundary walls.
* The maze exploration visits every reachable cell before going to the end cell. This guarantees the colour count but is not
  the shortest possible exploration.
* A tie in the colour counts lights no LED.
* Colour thresholds were tuned on the development world's lighting.

---

## 13. Troubleshooting

| Symptom | Likely cause / fix |
|---|---|
| `Device "distance_sensor_1" was not found` | The world sets `extensionSlot []`. Remove that line from the robot node so the PROTO default (the sensors) is used. |
| Start yaw is not ≈ ±3.14 | The IMU frame differs from what `nav_s1.py` assumes (`NORTH_YAW = π/2`, start heading −x). |
| Robot spins for a few seconds at the start | Expected: the `LOCALISE` state turns to face the right wall, then the bottom wall, to measure its position. |
| Robot stops at the maze entrance | Check the console `floor ->` lines; adjust `classify_floor()` thresholds or `MAZE_WALL_GAP`. |
| Controller crashes on import | Make sure `nav_s1.py`, `motion.py`, `maze_map.py` and `main_controller.py` are all in `controllers/main_controller/`. |
| Robot drives too slowly / too fast | Tune `CRUISE_WHEEL` (Section 1) and `CRUISE_WHEEL_SPEED` (maze). |

---

## 14. Possible improvements

* Replace full-maze exploration with an exploration that stops once the majority colour is mathematically decided
  (the early-stop logic was prototyped but is not used).
* Add more forward-facing distance sensors to reveal obstacles earlier and reduce scan manoeuvres.
* Scan-matching or landmark-based correction for odometry drift in the open field.
* A simpler Section 1 navigator (a smaller occupancy-set planner) matched the full one in offline tests; it could be used where
  explainability matters more than the extra recovery behaviours.
* Physical-robot port for Phase 2: replace the simulated sensors with real ToF / IR range sensors, add a colour sensor, and
  keep the same architecture (odometry → map → plan → follow, with a separate grid-based maze solver).

---

## Credits

* Competition: **PeraBots 2026**, EEES, Department of Electrical and Electronic Engineering, University of Peradeniya.
* Simulator: [Webots](https://cyberbotics.com/).
