#pragma once

#include <cstdint>

namespace cfg {

// Firmware Identification
inline constexpr const char* FW_VERSION = "0.4.0-full-s1-s2-s3";

// Serial, Wireless Debug Console & I2C
inline constexpr uint32_t    SERIAL_BAUD        = 115200;
inline constexpr bool        WIFI_DEBUG_ON_BOOT = true;          // Set false before official competition run
inline constexpr const char* WIFI_AP_SSID       = "Crusader-I";
inline constexpr const char* WIFI_AP_PASS       = "crusader123"; // Min 8 chars for WPA2
inline constexpr uint16_t    WIFI_TCP_PORT      = 23;            // Raw TCP / PlatformIO socket://192.168.4.1:23
inline constexpr uint16_t    WIFI_HTTP_PORT     = 80;            // Browser console: http://192.168.4.1
inline constexpr uint32_t    I2C_FREQ_HZ        = 100000;
inline constexpr uint16_t    I2C_TIMEOUT_MS     = 20;

// Drive & Encoders
inline constexpr float    WHEEL_DIAMETER_MM     = 43.0f;   // verify diameter (43 mm) vs radius
inline constexpr float    TRACK_WIDTH_MM        = 160.0f;  // bench-measured wheel-center to wheel-center
inline constexpr int32_t  ENC_COUNTS_PER_REV    = 1430;    // bench-verified: avg(7121, 7177) / 5 revs
inline constexpr float    COUNTS_PER_MM         = 10.586f; // 1430 / (pi * 43.0 mm)
inline constexpr uint32_t MOTOR_PWM_FREQ_HZ     = 20000;
inline constexpr uint8_t  MOTOR_PWM_BITS        = 10;
inline constexpr int16_t  MOTOR_PWM_MAX         = 1023;
inline constexpr bool     INVERT_LEFT_MOTOR     = false;
inline constexpr bool     INVERT_RIGHT_MOTOR    = true;   // bench-verified
inline constexpr bool     INVERT_LEFT_ENC       = false;  // bench-verified (+7121 forward)
inline constexpr bool     INVERT_RIGHT_ENC      = true;   // bench-verified (-7177 forward)
// Yaw must INCREASE when the robot turns LEFT (CCW seen from above); otherwise set true.
inline constexpr bool     INVERT_GYRO_Z         = true;   // bench-verified (-365.33 deg on +360 deg CCW)
inline constexpr uint32_t MOTOR_TEST_DEFAULT_MS = 800;
inline constexpr uint32_t MOTOR_TEST_MAX_MS     = 5000;

// Gripper & Lift Servos (50 Hz, 14-bit high-res PWM, 20 ms frame-synced slew)
inline constexpr uint32_t SERVO_FREQ_HZ           = 50;
inline constexpr uint8_t  SERVO_BITS              = 14;
inline constexpr uint32_t SERVO_UPDATE_MS         = 20;       // Synced to 50 Hz servo frame
inline constexpr uint16_t SERVO_MIN_US            = 500;
inline constexpr uint16_t SERVO_MAX_US            = 2500;
inline constexpr float    SERVO_PERIOD_US         = 20000.0f;
inline constexpr float    GRIP_OPEN               = 90.0f;    // bench-calibrated (jaws open)
inline constexpr float    GRIP_CLOSE_CUBE         = 140.0f;   // bench-calibrated (50 mm cube)
inline constexpr float    GRIP_CLOSE_CYL          = 142.0f;   // bench-calibrated (50 mm cylinder, +2 deg over cube)
inline constexpr float    LIFT_PICKUP             = 96.0f;    // bench-calibrated (floor pickup height)
inline constexpr float    LIFT_CARRY              = 85.0f;    // bench-calibrated (clear of floor while carrying)
inline constexpr float    LIFT_STOWED             = 30.0f;    // bench-calibrated (upright inside 200 mm envelope)
inline constexpr float    GRIP_SLEW_DEG_PER_SEC   = 90.0f;    // Smooth jaw open/close
inline constexpr float    LIFT_SLEW_DEG_PER_SEC   = 55.0f;    // Gentle lift/lower for 100 g payload

// Battery Monitor (47k / 12k divider)
inline constexpr float   BATT_DIVIDER_RATIO = 59.0f / 12.0f;
inline constexpr float   BATT_CAL_FACTOR    = 1.0f;   // TODO: trim against multimeter
inline constexpr float   BATT_LOW_V         = 10.8f;
inline constexpr uint8_t BATT_SAMPLES       = 16;

// UI (MCP23017 buttons)
inline constexpr uint32_t BUTTON_DEBOUNCE_MS = 20;

// Line Sensor Array (8-channel Pololu QTR-8A analog, bench-verified: white 339..775, black 2762..3772)
inline constexpr bool     LINE_USE_RC_MODE       = false;  // Analog ADC mode (QTR-8A)
inline constexpr uint16_t LINE_RC_TIMEOUT_US     = 2500;   // Unused in ADC mode
inline constexpr uint16_t LINE_RC_WHITE_US       = 250;    // Unused in ADC mode
inline constexpr uint16_t LINE_RC_BLACK_US       = 1800;   // Unused in ADC mode
inline constexpr uint16_t LINE_RAW_MIN           = 1850;   // Fallback white floor ADC
inline constexpr uint16_t LINE_RAW_MAX           = 3650;   // Fallback black line ADC
// Exact arena-measured per-channel QTR-8A white (MIN) and black (MAX) bounds (D1..D8 left to right)
inline constexpr uint16_t LINE_CH_MIN[8]         = {1200, 1350, 1880, 1850, 2060, 2060, 2100, 2380};
inline constexpr uint16_t LINE_CH_MAX[8]         = {3450, 3540, 3630, 3640, 3670, 3670, 3690, 3740};
inline constexpr bool     LINE_BLACK_IS_HIGH     = true;   // High ADC (~3000..3800) = black, Low ADC (~340..775) = white
inline constexpr bool     LINE_INVERT_ORDER      = true;   // Flipped: matches robot's physical left-to-right mounting frame
inline constexpr uint16_t LINE_BLACK_THRESH_NORM = 500;    // 0..1000 threshold (~2025 ADC: cleanly rejects edge shadows & locks black!)
inline constexpr uint8_t  LINE_CROSS_MIN_CH      = 5;      // >= 5 channels on black = T/Cross intersection
inline constexpr float    LINE_SENSOR_FWD_MM     = 80.0f;  // Bench-measured: 80 mm from wheel axle midpoint to QTR-8A bar
inline constexpr uint32_t LINE_DETECT_SUM_MIN    = 500;    // Min normalized sum to count as line detected

// IMU (MPU6050)
inline constexpr uint8_t  IMU_WHOAMI_A          = 0x68;
inline constexpr uint8_t  IMU_WHOAMI_B          = 0x75;
inline constexpr float    IMU_GYRO_LSB_PER_DPS  = 65.5f;     // +/-500 dps
inline constexpr float    IMU_ACCEL_LSB_PER_G   = 16384.0f;  // +/-2 g
inline constexpr float    GYRO_Z_SCALE          = 0.9854f;   // bench-verified: 360.0 / 365.33
inline constexpr uint16_t GYRO_BIAS_SAMPLES     = 500;

// ToF Sensors (VL53L0X x5 on main bus, XSHUT via MCP23017 GPB0..GPB4 -> 0x30..0x34)
inline constexpr uint16_t TOF_TIMEOUT_MS         = 50;
inline constexpr uint32_t TOF_TIMING_BUDGET_US   = 33000;
inline constexpr uint16_t TOF_XSHUT_DELAY_MS     = 10;
// Bench-verified offsets for 100 mm target: F0=100, FL=129, FR=156, L=106, R=103
inline constexpr int16_t  TOF_OFFSET_MM[5]       = {0, -29, -56, -6, -3};

// Downward Color Sensor (TCS34725 directly on main bus at 0x29)
inline constexpr uint8_t  TCS_ATIME         = 0xEB;    // ~50 ms integration
inline constexpr uint8_t  TCS_GAIN          = 0x01;    // 4x gain
inline constexpr uint8_t  TCS_ID_A          = 0x44;
inline constexpr uint8_t  TCS_ID_B          = 0x4D;
// White-balance reference from bench calibration on white surface (C=7973)
inline constexpr float    COLOR_WHITE_R     = 3007.0f;
inline constexpr float    COLOR_WHITE_G     = 2998.0f;
inline constexpr float    COLOR_WHITE_B     = 1658.0f;
inline constexpr uint16_t COLOR_MIN_CLEAR   = 150;     // Below this = dark/black
inline constexpr uint16_t COLOR_WHITE_MIN_C = 3500;    // High clear + balanced RGB = white
// Thresholds on white-balanced normalized (r', g', b') where white = (0.33, 0.33, 0.33)
inline constexpr float    COLOR_BLUE_RATIO  = 0.42f;   // bench blue: b'=0.47 (g'=0.34, r'=0.19)
inline constexpr float    COLOR_GREEN_RATIO = 0.37f;   // arena green: g'=0.39, b'=0.39, r'=0.22; bench green: g'=0.42, b'=0.28, r'=0.30
inline constexpr float    COLOR_RED_RATIO   = 0.48f;   // bench red: r'=0.66 (g'=0.15, b'=0.19)

// Section 1: Odometry + Occupancy Grid + A* + Pure Pursuit (ported from Phase 1 nav_s1.py)
// Arena geometry (meters): 2.44 m x 1.22 m, start bottom-right facing -X, gate top-left at x=0.22
inline constexpr float    S1_FIELD_W_M            = 2.44f;
inline constexpr float    S1_FIELD_H_M            = 1.22f;
inline constexpr float    S1_WALL_IN_M            = 0.006f;
inline constexpr float    S1_GATE_X0_M            = 0.101f;
inline constexpr float    S1_GATE_X1_M            = 0.339f;
inline constexpr float    S1_GATE_CX_M            = 0.220f;
inline constexpr float    S1_START_X_M            = 2.310f;  // Center of 25x25 cm RED start square
inline constexpr float    S1_START_Y_M            = 0.125f;
inline constexpr float    S1_START_TH_RAD         = 3.14159265f;  // Facing -X along 2.44 m wall
inline constexpr float    S1_NORTH_YAW_RAD        = 1.57079633f;  // +Y toward Section 2 Maze

// Physical sensor offsets from axle midpoint (meters; +x forward, +y left)
inline constexpr float    S1_SENS_F0_X_M          = 0.080f;
inline constexpr float    S1_SENS_F0_Y_M          = 0.000f;
inline constexpr float    S1_SENS_FL_X_M          = 0.073f;
inline constexpr float    S1_SENS_FL_Y_M          = 0.058f;
inline constexpr float    S1_SENS_FR_X_M          = 0.073f;
inline constexpr float    S1_SENS_FR_Y_M          = -0.058f;
inline constexpr float    S1_SENS_L_X_M           = 0.000f;
inline constexpr float    S1_SENS_L_Y_M           = 0.075f;
inline constexpr float    S1_SENS_R_X_M           = 0.000f;
inline constexpr float    S1_SENS_R_Y_M           = -0.075f;
inline constexpr float    S1_ROBOT_HALF_W_M       = 0.090f;  // Measured outer half-width

// Occupancy grid & A* planner (25 mm cells: 98 x 49 = 4802 cells)
inline constexpr float    S1_GRID_RES_M           = 0.025f;
inline constexpr int      S1_GRID_NX              = 98;      // ceil(2.44 / 0.025)
inline constexpr int      S1_GRID_NY              = 49;      // ceil(1.22 / 0.025)
inline constexpr float    S1_HARD_R_M             = 0.095f;  // 90 mm half-width + 5 mm margin
inline constexpr float    S1_HARD_RELAXED_R_M     = 0.070f;  // Fallback inflation for tight gaps
inline constexpr float    S1_SOFT_R_M             = 0.180f;  // Soft centering penalty radius
inline constexpr float    S1_SOFT_W               = 3.5f;    // Soft penalty weight in A*
inline constexpr float    S1_MAX_HIT_RANGE_M      = 0.70f;   // Trust VL53L0X hits up to 70 cm
inline constexpr float    S1_MAX_FREE_RANGE_M     = 0.45f;   // Free-space ray carving range
inline constexpr int16_t  S1_TOF_MAX_MM           = 1200;

// Timing & Rigifoam motor mapping (PWM on 0..255 scale; 60% = 153 verified on rigifoam)
inline constexpr uint32_t S1_LOOP_MS              = 20;      // 50 Hz control loop
inline constexpr uint32_t S1_LOG_MS               = 200;     // 5 Hz telemetry
inline constexpr float    S1_MIN_MOVE_PWM         = 140.0f;  // Static-friction floor on rigifoam
inline constexpr float    S1_MAX_DRIVE_PWM        = 205.0f;  // Safe top PWM (~80%)
inline constexpr float    S1_CRUISE_U             = 0.45f;   // Normalized forward cruise (~169 PWM)
inline constexpr float    S1_GATE_U               = 0.30f;   // Gentle speed through transition gate
inline constexpr float    S1_TURN_U               = 0.40f;   // Normalized in-place turn (~166 PWM)
inline constexpr float    S1_REVERSE_PWM          = 155.0f;  // Reverse recovery PWM (~61%)
inline constexpr float    S1_RAMP_PWM_PER_S       = 600.0f;  // Smooth ramp past static friction
inline constexpr uint32_t S1_MOTOR_WATCHDOG_MS    = 150;

// Pure Pursuit, wall-snap, reactive safety & recovery
inline constexpr float    S1_LOOKAHEAD_M          = 0.16f;
inline constexpr float    S1_KP_W                 = 1.6f;    // Heading error (rad) -> turn u
inline constexpr float    S1_W_MAX_U              = 0.55f;
inline constexpr float    S1_TURN_IN_RAD          = 0.80f;   // Enter in-place turn (~46 deg)
inline constexpr float    S1_TURN_OUT_RAD         = 0.30f;   // Exit in-place turn (~17 deg)
inline constexpr float    S1_WALL_SNAP_TOL_M      = 0.045f;  // Boundary wall-snap tolerance
inline constexpr float    S1_WALL_SNAP_ALPHA      = 0.08f;
inline constexpr float    S1_TOO_CLOSE_M          = 0.085f;  // Trigger short reverse
inline constexpr uint32_t S1_REVERSE_MS           = 300;
inline constexpr uint32_t S1_STUCK_MS             = 3500;
inline constexpr float    S1_STUCK_DIST_M         = 0.035f;
inline constexpr float    S1_STUCK_YAW_RAD        = 0.35f;
inline constexpr uint32_t S1_SCAN_TIMEOUT_MS      = 6500;
inline constexpr uint32_t S1_GYRO_ZERO_MS         = 500;
inline constexpr uint32_t S1_HAND_CLEAR_MS        = 1500;
inline constexpr uint32_t S1_MAX_RUN_MS           = 120000;
inline constexpr uint32_t S1_BATT_CHECK_MS        = 1000;
inline constexpr uint32_t S1_BATT_WARN_PERIOD_MS  = 15000;
inline constexpr float    S1_BATT_PRESENT_V       = 5.0f;

// Section 2: 9x4 Maze Exploration & 4-Clue Solver (ported from maze_map.py + motion.py)
inline constexpr uint8_t  S2_MAZE_COLS            = 9;
inline constexpr uint8_t  S2_MAZE_ROWS            = 4;
inline constexpr float    S2_CELL_SIZE_MM         = 250.0f;  // Wall-center to wall-center
inline constexpr float    S2_CLEAR_HALF_MM        = 119.0f;  // 238 mm / 2 clear cell half-width
inline constexpr float    S2_FRONT_CENTER_MM      = 39.0f;   // Exact geometric center F0 (119 - 80 mm)
inline constexpr float    S2_FRONT_STOP_MM        = 48.0f;   // Safe F0 stop target (gives corner swing clearance on turns!)
inline constexpr float    S2_TURN_MIN_FRONT_MM    = 46.0f;   // Back off before turning if F0 < 46 mm
inline constexpr float    S2_TURN_CLEAR_FRONT_MM  = 52.0f;   // Target F0 clearance during pre-turn back-off
inline constexpr float    S2_FRONT_1CELL_MM       = 289.0f;  // 250 + 39 mm: exact 1-cell-ahead flat front-wall center
inline constexpr float    S2_FRONT_ALIGN_TOL_MM   = 5.0f;    // Trigger ALIGN_FRONT if |F0 - target| > 5 mm
inline constexpr float    S2_SIDE_TARGET_MM       = 59.0f;   // Bench-verified from L+R = 118 mm (half = 59 mm)
inline constexpr int16_t  S2_WALL_THRESH_MM       = 145;     // Real front wall 35..85 mm; open cell > 250 mm (no grazed-post false walls!)
inline constexpr int16_t  S2_WALL_THRESH_SIDE_MM  = 145;     // Real side wall 20..105 mm; open cell > 220 mm (no missed side paths!)
inline constexpr bool     S2_EDGE_ALIGN_ENABLE    = false;   // Disabled: VL53L0X 25 deg cone + median lag adds +/-30 mm error
inline constexpr int16_t  S2_EDGE_WALL_MM         = 145;
inline constexpr int16_t  S2_EDGE_OPEN_MM         = 225;
inline constexpr float    S2_EDGE_OPEN_TO_WALL_MM = 92.0f;
inline constexpr float    S2_EDGE_WALL_TO_OPEN_MM = 142.0f;
inline constexpr float    S2_EDGE_MAX_CORR_MM     = 28.0f;
inline constexpr int16_t  S2_CORNER_GUARD_MM      = 74;      // FL/FR diagonal post keepout threshold
inline constexpr int16_t  S2_FRONT_USE_MM         = 200;     // Trust F0 stop target when front wall visible
inline constexpr int16_t  S2_EXIT_DOOR_OPEN_MM    = 230;     // Outer boundary reading > 230 mm = exit door

// Section 2 motion tuning (paper/vinyl maze floor — smooth precision above 134 PWM stiction floor)
inline constexpr uint32_t S2_LOOP_MS              = 20;      // 50 Hz control loop
inline constexpr uint32_t S2_LOG_MS               = 250;     // 4 Hz telemetry
inline constexpr float    S2_MIN_MOVE_PWM         = 134.0f;  // Verified paper-floor floor (118 stalled left wheel, 133+ glided)
inline constexpr float    S2_DRIVE_PWM            = 154.0f;  // Smooth deliberate cruise PWM (~60%)
inline constexpr float    S2_APPROACH_PWM         = 136.0f;  // Gentle cell-center approach PWM (~53%)
inline constexpr float    S2_TURN_BASE_PWM        = 118.0f;  // Base torque before PID + I-ramp breaks stiction (~46%)
inline constexpr float    S2_TURN_MAX_PWM         = 152.0f;  // Controlled slew turn PWM (~60%)
inline constexpr float    S2_TURN_TRIM_PWM        = 138.0f;  // Square / trim PWM (~54%)
inline constexpr float    S2_TURN_KP              = 2.1f;    // Turn PID proportional gain
inline constexpr float    S2_TURN_KI              = 6.0f;    // Turn PID integral gain (smoothly breaks stiction)
inline constexpr float    S2_TURN_KD              = 0.14f;   // Turn PID derivative damping on gyroZ dps
inline constexpr float    S2_RAMP_PWM_PER_S       = 600.0f;  // Smooth gentle acceleration (no wheel slip on paper)
inline constexpr uint32_t S2_MOTOR_WATCHDOG_MS    = 150;
inline constexpr float    S2_KP_HEADING           = 2.1f;    // Straight drive heading P gain
inline constexpr float    S2_KI_HEADING           = 2.0f;    // Auto-learns L/R motor speed mismatch (clamped +/-14)
inline constexpr float    S2_KD_HEADING           = 0.09f;   // Straight drive heading D damping
inline constexpr float    S2_KP_LATERAL           = 0.28f;   // Side error (mm) -> heading offset (deg) for centered turns
inline constexpr float    S2_MAX_LAT_OFFSET_DEG   = 13.0f;
inline constexpr float    S2_STEER_MAX_PWM        = 36.0f;
inline constexpr float    S2_TURN_TOL_DEG         = 2.0f;    // +/-2.0 deg PID settle window
inline constexpr uint32_t S2_POST_TURN_MS         = 110;     // Fresh ToF median fill after every turn
inline constexpr uint32_t S2_CELL_TIMEOUT_MS      = 4500;    // Generous timeout for slower precision speed
inline constexpr uint32_t S2_TURN_TIMEOUT_MS      = 3000;
inline constexpr uint32_t S2_OBSERVE_SETTLE_MS    = 140;
inline constexpr uint32_t S2_MAX_RUN_MS           = 420000;  // 7 min safety cap (plenty for full 9x4 exploration)
inline constexpr bool     S2_SQUARE_ENABLE        = true;    // Front-wall FL/FR drift squaring
inline constexpr int16_t  S2_SQUARE_TOL_MM        = 8;
inline constexpr int16_t  S2_SQUARE_MAX_DIFF_MM   = 70;
inline constexpr float    S2_SQUARE_MAX_DEG       = 10.0f;
inline constexpr float    S2_END_WEIGHT           = 0.5f;    // Frontier weighting toward endCell

// Section 3: Nine-Point Board, Pickup, Placement & END Zone (verified against Rulebook Fig 1/4/8)
// Coordinate frame: +X = Right (from S2 divider wall x=0 to right wall x=1220),
//                   +Y = Forward/North (from bottom wall y=0 to RED END wall y=2440).
// Yaw convention (CCW+): 0 deg = +X (East), +90 deg = +Y (North toward board/END), 180 deg = -X (West).
inline constexpr float    S3_ARENA_W_MM           = 1220.0f; // 1.22 m chamber width
inline constexpr float    S3_ARENA_H_MM           = 2440.0f; // 2.44 m chamber length
inline constexpr float    S3_CENTER_X_MM          = 610.0f;  // Centerline x = 610 mm
inline constexpr float    S3_ENTRY_Y_MM           = 220.0f;  // Maze exit doorway & entry black line y
inline constexpr float    S3_HANDOFF_X_MM         = 85.0f;   // Axle x after S2 EXIT_DRIVE (220 - 137 mm)
inline constexpr float    S3_STANDALONE_X_MM      = 60.0f;   // Default axle x for standalone 'run3' on RED doorway
inline constexpr float    S3_CROSS_Y_MM           = 440.0f;  // Pickup cross bar y (Green left, Blue right)
inline constexpr float    S3_PICKUP_OFFSET_X_MM   = 360.0f;  // 300 mm arm + 10 mm half-line + 50 mm half-square (Green=250, Blue=970)
inline constexpr float    S3_SOUTH_LANE_Y_MM      = 660.0f;  // Clear corridor between pickup (440) and Row 0 (940)
inline constexpr float    S3_NORTH_LANE_Y_MM      = 2060.0f; // Clear exit corridor between board top (1940) and END (2190)
inline constexpr float    S3_BOARD_ROW0_Y_MM      = 940.0f;  // Entrance row [6, 1, 8] center y
inline constexpr float    S3_BOARD_ROW_PITCH_MM   = 400.0f;  // 40 cm row pitch (Row0=940, Row1=1340, Row2=1740)
inline constexpr float    S3_BOARD_COL_PITCH_MM   = 300.0f;  // 30 cm col pitch (Col0=310, Col1=610, Col2=910)
inline constexpr float    S3_BOARD_LINE_Y0_MM     = 740.0f;  // Bottom horizontal black grid line of board
inline constexpr float    S3_BOARD_SPINE_L_X_MM   = 460.0f;  // Inner-left vertical black grid line (between Col 0 & Col 1)
inline constexpr float    S3_BOARD_SPINE_R_X_MM   = 760.0f;  // Inner-right vertical black grid line (between Col 1 & Col 2)
inline constexpr float    S3_BOX_HALF_Y_MM        = 200.0f;  // Distance from horizontal black line (y_line) to box center (y_box)
inline constexpr float    S3_MARGIN_X_MM          = 160.0f;  // Outer board border lines (x=160 & x=1060)
inline constexpr float    S3_END_Y_MM             = 2315.0f; // Center of 25x25 cm RED END zone (2190..2440)
inline constexpr float    S3_END_RED_CREEP_MM     = 115.0f;  // Advance after detecting RED edge to sit squarely inside END zone
inline constexpr int16_t  S3_END_WALL_STOP_F0_MM  = 80;      // Stop safely before top outer wall (2440 - 80 - 80 = 2280 mm)

// Section 3 hybrid line-following tuning (toggle at runtime via 's3mode line' / 's3mode enc')
inline constexpr bool     S3_USE_LINE_DEFAULT     = true;    // Hybrid QTR-8A line-following + Gyro/Enc + ToF wall-snap
inline constexpr float    S3_LINE_KP_DEG          = 4.5f;    // Smooth line centroid -> heading offset deg
inline constexpr float    S3_LINE_KD_DEG          = 0.25f;   // Line derivative damping
inline constexpr float    S3_LINE_MAX_OFFSET_DEG  = 16.0f;   // Bounded heading correction so gyro always prevents spin-out
inline constexpr float    S3_LINE_CROSS_WIN_MM    = 110.0f;  // Accept T/Cross/L snap within +/-110 mm of expected sensor arrival

// Section 3 gripper geometry & laser-assisted pickup capture (tune S3_GRIP_REACH_MM on bench if needed!)
inline constexpr float    S3_GRIP_REACH_MM        = 125.0f;  // Wheel axle center -> center of gripped 50 mm piece
inline constexpr float    S3_PIECE_HALF_MM        = 25.0f;   // Half-width of 50 mm cube / 50 mm dia cylinder
inline constexpr bool     S3_PICKUP_F0_LOCK_EN    = true;    // Use F0 ToF in [55..155 mm] to lock onto real piece position
inline constexpr int16_t  S3_PICKUP_F0_MIN_MM     = 55;
inline constexpr int16_t  S3_PICKUP_F0_MAX_MM     = 155;
inline constexpr float    S3_PICKUP_F0_TOL_MM     = 80.0f;   // Max deviation from CAD expectation to trust F0 lock
inline constexpr float    S3_RELEASE_CLEAR_MM     = 90.0f;   // Reverse this far with open jaws before raising lift to stow
inline constexpr uint32_t S3_SERVO_SETTLE_MS      = 350;     // Extra settle after smooth slew completes

// Section 3 motion tuning (reuses verified paper/vinyl floor PID turn & straight gains)
inline constexpr uint32_t S3_LOOP_MS              = 20;      // 50 Hz control loop
inline constexpr uint32_t S3_LOG_MS               = 250;     // 4 Hz wireless telemetry
inline constexpr float    S3_MIN_MOVE_PWM         = 134.0f;
inline constexpr float    S3_DRIVE_PWM            = 154.0f;
inline constexpr float    S3_APPROACH_PWM         = 136.0f;
inline constexpr float    S3_PICKUP_PWM           = 140.0f;
inline constexpr float    S3_TURN_BASE_PWM        = 118.0f;
inline constexpr float    S3_TURN_MAX_PWM         = 152.0f;
inline constexpr float    S3_TURN_KP              = 2.1f;
inline constexpr float    S3_TURN_KI              = 6.0f;
inline constexpr float    S3_TURN_KD              = 0.14f;
inline constexpr float    S3_TURN_TOL_DEG         = 1.8f;
inline constexpr uint32_t S3_POST_TURN_MS         = 110;
inline constexpr float    S3_KP_HEADING           = 2.1f;
inline constexpr float    S3_KI_HEADING           = 2.0f;
inline constexpr float    S3_KD_HEADING           = 0.09f;
inline constexpr float    S3_STEER_MAX_PWM        = 36.0f;
inline constexpr float    S3_RAMP_PWM_PER_S       = 600.0f;
inline constexpr uint32_t S3_MOTOR_WATCHDOG_MS    = 150;
inline constexpr uint32_t S3_DRIVE_TIMEOUT_MS     = 9000;
inline constexpr uint32_t S3_TURN_TIMEOUT_MS      = 3200;
inline constexpr uint32_t S3_MAX_RUN_MS           = 180000;  // 3 min safety cap

}  // namespace cfg
