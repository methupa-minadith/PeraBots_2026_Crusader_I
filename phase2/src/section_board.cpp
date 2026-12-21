#include "section_board.h"

#include <Arduino.h>
#include "wifi_serial.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "cal_nvs.h"
#include "hal_drive.h"
#include "hal_gripper.h"
#include "hal_sensors.h"
#include "hal_ui.h"
#include "pins.h"
#include "robot_settings.h"

namespace section3 {

namespace {

// Magic square matching cal_nvs.cpp (row 0 = entrance, col 0 = robot's left)
inline constexpr uint8_t kMagic[3][3] = {
    {6, 1, 8},
    {7, 5, 3},
    {2, 9, 4}
};

// Grid headings in CCW-positive world yaw convention:
//   0 deg = +X (East), +90 deg = +Y (North toward board/END), 180 deg = -X (West)
enum class St {
    IDLE,
    CALIB,
    ARMED,
    EXEC_SETTLE,
    EXEC_TURN,
    EXEC_POST_TURN,
    EXEC_DRIVE,
    EXEC_SERVO
};

enum class StepKind : uint8_t {
    SETTLE,
    TURN,
    DRIVE_FWD,
    DRIVE_REV,
    SERVO_MOVE
};

inline constexpr uint16_t FLAG_NONE            = 0;
inline constexpr uint16_t FLAG_SNAP_ENTRY      = 1U << 0;  // Entry drive +X: snap x via F0, measure y via R-90
inline constexpr uint16_t FLAG_USE_ENTRY_Y     = 1U << 1;  // Drive +Y from entry line to pickup cross using measured y
inline constexpr uint16_t FLAG_PICKUP_F0_LOCK  = 1U << 2;  // Laser-assisted capture on 50 mm piece
inline constexpr uint16_t FLAG_USE_LAST_PICKUP = 1U << 3;  // Reverse exact actual pickup distance back to centerline
inline constexpr uint16_t FLAG_STOP_RED_END    = 1U << 4;  // Final drive into 25x25 cm RED END zone
inline constexpr uint16_t FLAG_GUARD_FRONT     = 1U << 5;  // Stop early if F0 unexpectedly < 45 mm (stowed only!)
inline constexpr uint16_t FLAG_FOLLOW_LINE     = 1U << 6;  // Layer bounded line-centroid PID onto gyro heading
inline constexpr uint16_t FLAG_STOP_CROSS      = 1U << 7;  // Snap axle onto +/T cross when >=5 ch see black
inline constexpr uint16_t FLAG_STOP_LEFT_T     = 1U << 8;  // Snap axle onto left-branching T/L corner
inline constexpr uint16_t FLAG_STOP_RIGHT_T    = 1U << 9;  // Snap axle onto right-branching T/L corner
inline constexpr uint16_t FLAG_SNAP_TOP_WALL   = 1U << 10; // Exit climb +Y (stowed): snap y=1940 via F0=420 mm to top wall
inline constexpr uint16_t FLAG_SNAP_EXIT_X     = 1U << 11; // Top line -> (610,1940) (stowed): snap x=610 via F0=530 mm to outer wall

struct Step {
    StepKind    kind  = StepKind::SETTLE;
    float       arg1  = 0.0f;  // TURN: yawDeg | DRIVE: distMm | SERVO: gripDeg (<0=keep) | SETTLE: ms
    float       arg2  = 0.0f;  // DRIVE: yawDeg | SERVO: liftDeg (<0=keep)
    float       arg3  = 0.0f;  // DRIVE_REV: liftStowAfterMm (>0) | SERVO: settleMs
    uint16_t    flags = FLAG_NONE;
    const char* label = "";
};

inline constexpr int kMaxSteps = 64;

struct TofFilter {
    int16_t buf[3] = {cfg::S1_TOF_MAX_MM, cfg::S1_TOF_MAX_MM, cfg::S1_TOF_MAX_MM};
    uint8_t idx    = 0;
    int16_t value  = cfg::S1_TOF_MAX_MM;

    void reset() {
        buf[0] = buf[1] = buf[2] = cfg::S1_TOF_MAX_MM;
        idx   = 0;
        value = cfg::S1_TOF_MAX_MM;
    }

    static int16_t median3(int16_t a, int16_t b, int16_t c) {
        if (a > b) { int16_t t = a; a = b; b = t; }
        if (b > c) { int16_t t = b; b = c; c = t; }
        if (a > b) { int16_t t = a; a = b; b = t; }
        return b;
    }

    void push(int16_t v) {
        buf[idx] = v;
        idx = static_cast<uint8_t>((idx + 1U) % 3U);
        value = median3(buf[0], buf[1], buf[2]);
    }
};

// Mission plan & solved state
bool              gUseLine          = cfg::S3_USE_LINE_DEFAULT;
cal::Section3Plan gDecoded{};
uint8_t           gTargetCell       = 0;
int8_t            gTargetBoardR     = -1;
int8_t            gTargetBoardC     = -1;
bool              gFallbackCell     = false;
bool              gStartFromCross   = false;
bool              gFromMazeHandoff  = false;

Step              gSteps[kMaxSteps];
int               gStepCount        = 0;
int               gStepIdx          = 0;

// Runtime control state
St                      gState            = St::IDLE;
bool                    gCompleted        = false;
TofFilter               gTof[TOF_COUNT];
int16_t                 gRawTof[TOF_COUNT] = {
    cfg::S1_TOF_MAX_MM, cfg::S1_TOF_MAX_MM, cfg::S1_TOF_MAX_MM,
    cfg::S1_TOF_MAX_MM, cfg::S1_TOF_MAX_MM
};
hal::sensors::line::State gLine{};
float                   gPrevLinePos      = 0.0f;
bool                    gHadLinePrev      = false;
bool                    gLineCrossSnapped = false;
uint8_t                 gLineCrossHits    = 0;

float    gRefYawDeg          = 0.0f;
float    gTargetYawDeg       = 0.0f;
float    gPrevYawDeg         = 0.0f;
float    gYawRateDps         = 0.0f;

float    gStepStartOdomMm    = 0.0f;
float    gStepTargetMm       = 0.0f;
float    gStepNominalMm      = 0.0f;
float    gStepStartXMm       = 0.0f;
float    gEntryYAccMm        = 0.0f;
uint16_t gEntryYCount        = 0;
float    gEntryYMeasuredMm   = cfg::S3_ENTRY_Y_MM;
bool     gEntryXLocked       = false;
uint8_t  gEntryXHits         = 0;

bool     gPickupF0Usable     = false;
bool     gPickupF0Locked     = false;
uint8_t  gPickupF0Hits       = 0;
int16_t  gPickupF0StartMm    = cfg::S1_TOF_MAX_MM;
float    gPickupPieceDistMm  = cfg::S3_PICKUP_OFFSET_X_MM;
float    gLastPickupDriveMm  = cfg::S3_PICKUP_OFFSET_X_MM - cfg::S3_GRIP_REACH_MM;
bool     gIsPickupTest       = false;
bool     gRevLiftTriggered   = false;
bool     gEndRedDetected     = false;
uint8_t  gEndRedHits         = 0;
uint8_t  gEndWallHits        = 0;
uint32_t gServoDoneMs        = 0;
bool     gServoReached       = false;

float    gTurnErrInt         = 0.0f;
float    gTurnPrevErr        = 0.0f;
uint8_t  gSettleCount        = 0;
float    gDriveTrimPwm       = 0.0f;
float    gTgtL               = 0.0f;
float    gTgtR               = 0.0f;
float    gAppL               = 0.0f;
float    gAppR               = 0.0f;

int64_t  gCalSumZ            = 0;
uint32_t gCalCount           = 0;
uint32_t gRunT0              = 0;
uint32_t gStateT0            = 0;
uint32_t gLastTickMs         = 0;
uint32_t gLastLogMs          = 0;

float clampf(float v, float lo, float hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

float wrap180(float deg) {
    while (deg > 180.0f)  deg -= 360.0f;
    while (deg <= -180.0f) deg += 360.0f;
    return deg;
}

float rampToward(float cur, float tgt, float maxStep) {
    float diff = tgt - cur;
    if (diff > maxStep)  return cur + maxStep;
    if (diff < -maxStep) return cur - maxStep;
    return tgt;
}

int16_t toDuty(float pwm255) {
    float clamped = clampf(pwm255, -255.0f, 255.0f);
    return static_cast<int16_t>(lroundf((clamped / 255.0f) * static_cast<float>(cfg::MOTOR_PWM_MAX)));
}

float odomMm() {
    float avgCnt = 0.5f * static_cast<float>(hal::drive::encLeft() + hal::drive::encRight());
    return avgCnt / cfg::COUNTS_PER_MM;
}

void stopDriveImmediate() {
    gTgtL = gTgtR = gAppL = gAppR = 0.0f;
    hal::drive::stop();
}

void resetTurnController() {
    gTurnErrInt  = 0.0f;
    gTurnPrevErr = 0.0f;
    gSettleCount = 0;
}

void pollAllTof() {
    for (uint8_t i = 0; i < TOF_COUNT; ++i) {
        if (!hal::sensors::tof::present(i)) {
            continue;
        }
        int16_t mm = 0;
        if (hal::sensors::tof::poll(i, mm)) {
            int16_t clean = (mm <= 0 || mm > cfg::S1_TOF_MAX_MM) ? cfg::S1_TOF_MAX_MM : mm;
            gRawTof[i] = clean;
            gTof[i].push(clean);
        }
    }
}

int16_t frontSafeMm() {
    return (gRawTof[0] < gTof[0].value) ? gRawTof[0] : gTof[0].value;
}

bool cellToBoardRC(uint8_t cellNum, int8_t& outR, int8_t& outC) {
    for (int8_t r = 0; r < 3; ++r) {
        for (int8_t c = 0; c < 3; ++c) {
            if (kMagic[r][c] == cellNum) {
                outR = r;
                outC = c;
                return true;
            }
        }
    }
    return false;
}

void pickFallbackTargetCell(const cal::MazeClues& clues) {
    auto isOcc = [&](uint8_t cell) -> bool {
        return cell == clues.blueTiles || cell == clues.greenTiles ||
               cell == clues.rightTurns || cell == clues.leftTurns;
    };
    static constexpr uint8_t kPriority[9] = {5, 1, 9, 7, 3, 6, 8, 2, 4};
    for (uint8_t cell : kPriority) {
        int8_t br = -1, bc = -1;
        if (!isOcc(cell) && cellToBoardRC(cell, br, bc)) {
            gTargetCell   = cell;
            gTargetBoardR = br;
            gTargetBoardC = bc;
            gFallbackCell = true;
            return;
        }
    }
}

void pushStep(StepKind kind, float a1, float a2, float a3, uint16_t flags, const char* label) {
    if (gStepCount >= kMaxSteps) {
        return;
    }
    gSteps[gStepCount++] = Step{kind, a1, a2, a3, flags, label};
}

// Build complete obstacle-free grid-line mission plan from saved NVS clues.
// Every single board segment follows the 20 mm black grid lines (x=460/760, y=740/1140/1540/1940),
// which stay 35..85 mm clear of ALL 9 box centers (so collisions with existing or placed pieces are impossible!).
// Works identically in Hybrid Line mode ('s3mode line') AND pure Encoder+Gyro mode ('s3mode enc').
bool buildMissionPlan(bool fromCross, bool fromMaze) {
    gStepCount    = 0;
    gStepIdx      = 0;
    gTargetCell   = 0;
    gTargetBoardR = -1;
    gTargetBoardC = -1;
    gFallbackCell = false;

    const cal::MazeClues& clues = cal::clues();
    if (!clues.valid) {
        return false;
    }
    gDecoded = cal::solveSection3(clues);
    if (gDecoded.isTie) {
        gDecoded.isBlueClan = true;
    }

    if (gDecoded.winCell != 0 && gDecoded.winRow >= 0 && gDecoded.winCol >= 0) {
        gTargetCell   = gDecoded.winCell;
        gTargetBoardR = gDecoded.winRow;
        gTargetBoardC = gDecoded.winCol;
    } else {
        pickFallbackTargetCell(clues);
    }
    if (gTargetBoardR < 0 || gTargetBoardC < 0) {
        return false;
    }

    const bool   isBlue   = gDecoded.isBlueClan;
    const int8_t winR     = gTargetBoardR;  // 0=Ent [6,1,8], 1=Mid [7,5,3], 2=Exit [2,9,4]
    const int8_t winC     = gTargetBoardC;  // 0=Left, 1=Center, 2=Right
    const bool   useRightSpine = (winC == 2);
    const float  toSpineYaw    = useRightSpine ? 0.0f : 180.0f;
    const float  fromSpineYaw  = useRightSpine ? 180.0f : 0.0f;
    const float  halfColMm     = cfg::S3_BOARD_COL_PITCH_MM * 0.5f;  // 150 mm

    // 0. Always initialize & stow gripper FIRST (lift=30 deg, grip=90 deg) so arm never blocks F0 or drags!
    pushStep(StepKind::SERVO_MOVE, cfg::GRIP_OPEN, cfg::LIFT_STOWED, 150.0f, FLAG_NONE, "SERVO_INIT_STOW");

    // 1. Entry sequence: RED doorway (+X) -> L-corner (610, 220) -> Pickup Cross (610, 440)
    if (!fromCross) {
        float x0 = fromMaze ? cfg::S3_HANDOFF_X_MM : cfg::S3_STANDALONE_X_MM;
        pushStep(StepKind::SETTLE, 120.0f, 0.0f, 0.0f, FLAG_NONE, "ENTRY_SETTLE");
        pushStep(StepKind::DRIVE_FWD, cfg::S3_CENTER_X_MM - x0, 0.0f, 0.0f,
                 FLAG_FOLLOW_LINE | FLAG_SNAP_ENTRY | FLAG_STOP_LEFT_T,
                 "ENTRY_TO_CORNER");
        pushStep(StepKind::TURN, 90.0f, 0.0f, 0.0f, FLAG_NONE, "TURN_NORTH");
        pushStep(StepKind::DRIVE_FWD, cfg::S3_CROSS_Y_MM - cfg::S3_ENTRY_Y_MM, 90.0f, 0.0f,
                 FLAG_FOLLOW_LINE | FLAG_STOP_CROSS | FLAG_USE_ENTRY_Y,
                 "DRIVE_TO_CROSS");
    } else {
        pushStep(StepKind::SETTLE, 120.0f, 0.0f, 0.0f, FLAG_NONE, "CROSS_SETTLE");
    }

    // 2. Pickup sequence at Cross (610, 440)
    float pickYaw = isBlue ? 0.0f : 180.0f;
    pushStep(StepKind::TURN, pickYaw, 0.0f, 0.0f, FLAG_NONE, isBlue ? "TURN_BLUE_CYL" : "TURN_GREEN_CUBE");
    pushStep(StepKind::SERVO_MOVE, cfg::GRIP_OPEN, cfg::LIFT_PICKUP, cfg::S3_SERVO_SETTLE_MS,
             FLAG_NONE, "LOWER_FOR_PICKUP");

    float nomPickDist = cfg::S3_PICKUP_OFFSET_X_MM - cfg::S3_GRIP_REACH_MM;  // 360 - 125 = 235 mm
    pushStep(StepKind::DRIVE_FWD, nomPickDist, pickYaw, 0.0f,
             FLAG_FOLLOW_LINE | FLAG_PICKUP_F0_LOCK, "APPROACH_PIECE");

    float closeDeg = isBlue ? cfg::GRIP_CLOSE_CYL : cfg::GRIP_CLOSE_CUBE;
    pushStep(StepKind::SERVO_MOVE, closeDeg, -1.0f, cfg::S3_SERVO_SETTLE_MS, FLAG_NONE, "CLOSE_JAWS");
    pushStep(StepKind::SERVO_MOVE, -1.0f, cfg::LIFT_CARRY, 250.0f, FLAG_NONE, "LIFT_CARRY");
    pushStep(StepKind::DRIVE_REV, nomPickDist, pickYaw, 0.0f, FLAG_USE_LAST_PICKUP, "BACK_TO_CENTERLINE");
    pushStep(StepKind::TURN, 90.0f, 0.0f, 0.0f, FLAG_NONE, "TURN_TO_BOARD");

    // 3. Follow centerline stem (x=610) North 300 mm to Board Entry T-junction (610, 740)
    //    (No FLAG_GUARD_FRONT while carrying a piece in front of F0!)
    pushStep(StepKind::DRIVE_FWD, cfg::S3_BOARD_LINE_Y0_MM - cfg::S3_CROSS_Y_MM, 90.0f, 0.0f,
             FLAG_FOLLOW_LINE | FLAG_STOP_CROSS, "DRIVE_TO_BOARD_T");

    // 4. Follow black grid lines to placement point (x_box, y_line = 740 + 400*winR), ending facing +Y (+90 deg)
    if (winR == 0 && winC == 1) {
        // Cell #1: already centered on (610, 740) facing +Y!
    } else if (winR == 0) {
        // Cell #6 (Col 0) or #8 (Col 2): follow bottom board line y=740 past spine to x_box
        pushStep(StepKind::TURN, toSpineYaw, 0.0f, 0.0f, FLAG_NONE, "TURN_TO_SPINE");
        if (gUseLine) {
            uint16_t spineTFlag = useRightSpine ? FLAG_STOP_LEFT_T : FLAG_STOP_RIGHT_T;
            pushStep(StepKind::DRIVE_FWD, halfColMm, toSpineYaw, 0.0f,
                     FLAG_FOLLOW_LINE | spineTFlag, "TO_SPINE_T");
            pushStep(StepKind::DRIVE_FWD, halfColMm, toSpineYaw, 0.0f,
                     FLAG_FOLLOW_LINE, "TO_ROW0_BOX");
        } else {
            pushStep(StepKind::DRIVE_FWD, cfg::S3_BOARD_COL_PITCH_MM, toSpineYaw, 0.0f,
                     FLAG_NONE, "TO_ROW0_BOX");
        }
        pushStep(StepKind::TURN, 90.0f, 0.0f, 0.0f, FLAG_NONE, "FACE_TARGET_BOX");
    } else {
        // Row 1 (#7,#5,#3) or Row 2 (#2,#9,#4):
        //   (610,740) -> (x_spine,740) -> climb x_spine winR rows -> shift 150 mm along y_line to x_box -> face +Y
        uint16_t spineTFlag = useRightSpine ? FLAG_STOP_LEFT_T : FLAG_STOP_RIGHT_T;
        pushStep(StepKind::TURN, toSpineYaw, 0.0f, 0.0f, FLAG_NONE, "TURN_TO_SPINE");
        pushStep(StepKind::DRIVE_FWD, halfColMm, toSpineYaw, 0.0f,
                 FLAG_FOLLOW_LINE | spineTFlag, "TO_SPINE_T");
        pushStep(StepKind::TURN, 90.0f, 0.0f, 0.0f, FLAG_NONE, "TURN_UP_SPINE");
        if (gUseLine) {
            for (int r = 0; r < winR; ++r) {
                pushStep(StepKind::DRIVE_FWD, cfg::S3_BOARD_ROW_PITCH_MM, 90.0f, 0.0f,
                         FLAG_FOLLOW_LINE | FLAG_STOP_CROSS, "CLIMB_SPINE_ROW");
            }
        } else {
            pushStep(StepKind::DRIVE_FWD, static_cast<float>(winR) * cfg::S3_BOARD_ROW_PITCH_MM, 90.0f, 0.0f,
                     FLAG_NONE, "CLIMB_SPINE");
        }
        float toBoxYaw = (winC == 0) ? 180.0f : 0.0f;  // Col0 is -150 from 460; Col1 is +150 from 460; Col2 is +150 from 760
        pushStep(StepKind::TURN, toBoxYaw, 0.0f, 0.0f, FLAG_NONE, "TURN_ALONG_ROW");
        pushStep(StepKind::DRIVE_FWD, halfColMm, toBoxYaw, 0.0f,
                 FLAG_FOLLOW_LINE, "TO_TARGET_ALIGN");
        pushStep(StepKind::TURN, 90.0f, 0.0f, 0.0f, FLAG_NONE, "FACE_TARGET_BOX");
    }

    // 5. Place piece DEAD CENTER in target box (y_box = y_line + 200 mm)
    //    Advance (200 - S3_GRIP_REACH_MM = 75 mm), lower, release, reverse 105 mm clear, stow, nudge 30 mm back to y_line!
    float intoBoxMm = cfg::S3_BOX_HALF_Y_MM - cfg::S3_GRIP_REACH_MM;  // 75 mm nominal
    if (intoBoxMm > 4.0f) {
        pushStep(StepKind::DRIVE_FWD, intoBoxMm, 90.0f, 0.0f, FLAG_NONE, "ENTER_TARGET_BOX");
    }
    pushStep(StepKind::SERVO_MOVE, -1.0f, cfg::LIFT_PICKUP, 250.0f, FLAG_NONE, "LOWER_TO_PLACE");
    pushStep(StepKind::SERVO_MOVE, cfg::GRIP_OPEN, -1.0f, cfg::S3_SERVO_SETTLE_MS, FLAG_NONE, "OPEN_RELEASE");

    float revClearMm = (intoBoxMm >= cfg::S3_RELEASE_CLEAR_MM) ? intoBoxMm : (cfg::S3_RELEASE_CLEAR_MM + 15.0f);  // 105 mm
    pushStep(StepKind::DRIVE_REV, revClearMm, 90.0f, 0.0f, FLAG_NONE, "BACK_OFF_PIECE");
    pushStep(StepKind::SERVO_MOVE, cfg::GRIP_OPEN, cfg::LIFT_STOWED, 250.0f, FLAG_NONE, "STOW_LIFT");
    float nudgeBackMm = revClearMm - intoBoxMm;  // 30 mm back onto horizontal black line y_line
    if (nudgeBackMm > 4.0f) {
        pushStep(StepKind::DRIVE_FWD, nudgeBackMm, 90.0f, 0.0f, FLAG_NONE, "REJOIN_ROW_LINE");
    }

    // 6. Follow black grid lines from (x_box, y_line) -> (x_spine, y_line) -> (x_spine, 1940) -> (610, 1940) -> RED END!
    //    Gripper is now STOWED (F0 clear!).
    float backToSpineYaw = (winC == 0) ? 0.0f : 180.0f;  // Col0 (310->460) is +X; Col1 (610->460) & Col2 (910->760) are -X
    uint16_t retSpineFlag = FLAG_STOP_CROSS;
    if (winR == 0) {
        // Bottom border y=740: spine goes only +Y (LEFT when driving +X, RIGHT when driving -X)
        retSpineFlag = (backToSpineYaw == 0.0f) ? FLAG_STOP_LEFT_T : FLAG_STOP_RIGHT_T;
    }
    pushStep(StepKind::TURN, backToSpineYaw, 0.0f, 0.0f, FLAG_NONE, "TURN_BACK_SPINE");
    pushStep(StepKind::DRIVE_FWD, halfColMm, backToSpineYaw, 0.0f,
             FLAG_FOLLOW_LINE | retSpineFlag, "RETURN_SPINE_T");

    pushStep(StepKind::TURN, 90.0f, 0.0f, 0.0f, FLAG_NONE, "TURN_EXIT_NORTH");
    int rowsToTop = 3 - winR;  // 3 for Row0, 2 for Row1, 1 for Row2 -> ends on top border y=1940!
    if (gUseLine) {
        for (int r = 0; r < rowsToTop; ++r) {
            uint16_t topSnap = (r == rowsToTop - 1) ? FLAG_SNAP_TOP_WALL : FLAG_NONE;
            pushStep(StepKind::DRIVE_FWD, cfg::S3_BOARD_ROW_PITCH_MM, 90.0f, 0.0f,
                     FLAG_FOLLOW_LINE | FLAG_STOP_CROSS | topSnap, "EXIT_CLIMB_ROW");
        }
    } else {
        pushStep(StepKind::DRIVE_FWD, static_cast<float>(rowsToTop) * cfg::S3_BOARD_ROW_PITCH_MM, 90.0f, 0.0f,
                 FLAG_SNAP_TOP_WALL, "EXIT_CLIMB_TOP");
    }

    // Top border y=1940: drive 150 mm from x_spine to Exit T-junction (610, 1940)
    // From 460 -> 610 (+X), exit stem goes +Y (LEFT branch); from 760 -> 610 (-X), exit stem goes +Y (RIGHT branch)
    uint16_t exitTFlag = useRightSpine ? FLAG_STOP_RIGHT_T : FLAG_STOP_LEFT_T;
    pushStep(StepKind::TURN, fromSpineYaw, 0.0f, 0.0f, FLAG_NONE, "TURN_TO_EXIT_T");
    pushStep(StepKind::DRIVE_FWD, halfColMm, fromSpineYaw, 0.0f,
             FLAG_FOLLOW_LINE | exitTFlag | FLAG_SNAP_EXIT_X, "DRIVE_TO_EXIT_T");

    // 7. Turn +Y onto black exit line (x=610, y=1940 -> 2190) and enter 25x25 cm RED END zone (2190..2440)
    pushStep(StepKind::TURN, 90.0f, 0.0f, 0.0f, FLAG_NONE, "TURN_TO_END");
    float topLineY = cfg::S3_BOARD_LINE_Y0_MM + 3.0f * cfg::S3_BOARD_ROW_PITCH_MM;  // 1940 mm
    float toEndMm  = cfg::S3_END_Y_MM - topLineY;                                   // 375 mm
    pushStep(StepKind::DRIVE_FWD, toEndMm, 90.0f, 0.0f,
             FLAG_FOLLOW_LINE | FLAG_STOP_RED_END, "DRIVE_TO_END");

    return true;
}

float stepWorldYaw(float relYawDeg) {
    return wrap180(gRefYawDeg + relYawDeg);
}

void beginStep(int idx, uint32_t now) {
    if (idx >= gStepCount) {
        stopDriveImmediate();
        hal::gripper::detach(hal::gripper::Servo::Grip);
        hal::gripper::detach(hal::gripper::Servo::Lift);
        gCompleted = !gIsPickupTest;
        gState     = St::IDLE;
        hal::ui::setRgb(0, 50, 0);  // Solid Green = Complete!
        if (gIsPickupTest) {
            Console.printf("[PICKTEST] COMPLETE! (%s, approach=%.0f mm, %.1f s)\r\n",
                           gDecoded.isBlueClan ? "BLUE CYLINDER" : "GREEN CUBE",
                           gLastPickupDriveMm,
                           static_cast<float>(now - gRunT0) * 0.001f);
        } else {
            Console.printf("[S3] QUEST COMPLETE! Placed %s on Cell #%u & reached END zone in %.1f s!\r\n",
                           gDecoded.isBlueClan ? "BLUE CYLINDER" : "GREEN CUBE",
                           gTargetCell,
                           static_cast<float>(now - gRunT0) * 0.001f);
        }
        return;
    }

    const Step& st = gSteps[idx];
    gStateT0 = now;

    switch (st.kind) {
        case StepKind::SETTLE:
            stopDriveImmediate();
            gState = St::EXEC_SETTLE;
            Console.printf("[S3] STEP %d/%d: %s (%.0f ms)\r\n", idx + 1, gStepCount, st.label, st.arg1);
            break;

        case StepKind::TURN:
            stopDriveImmediate();
            resetTurnController();
            gTargetYawDeg = stepWorldYaw(st.arg1);
            gState        = St::EXEC_TURN;
            Console.printf("[S3] STEP %d/%d: %s (yaw -> %+.0f deg)\r\n", idx + 1, gStepCount, st.label, st.arg1);
            break;

        case StepKind::DRIVE_FWD: {
            gTargetYawDeg    = stepWorldYaw(st.arg2);
            gStepStartOdomMm = odomMm();
            gStepTargetMm    = st.arg1;
            gStepNominalMm   = st.arg1;
            gStepStartXMm    = gFromMazeHandoff ? cfg::S3_HANDOFF_X_MM : cfg::S3_STANDALONE_X_MM;

            if ((st.flags & FLAG_USE_ENTRY_Y) != 0U) {
                gStepTargetMm  = clampf(cfg::S3_CROSS_Y_MM - gEntryYMeasuredMm, 140.0f, 300.0f);
                gStepNominalMm = gStepTargetMm;
                Console.printf("[S3] Using measured entry y=%.0f mm -> drive %.0f mm to pickup cross\r\n",
                               gEntryYMeasuredMm, gStepTargetMm);
            }

            gEntryXLocked     = false;
            gEntryXHits       = 0;
            gEntryYAccMm      = 0.0f;
            gEntryYCount      = 0;
            gPickupF0Locked   = false;
            gPickupF0Hits     = 0;
            gPickupF0StartMm  = gTof[0].value;
            gEndRedDetected   = false;
            gEndRedHits       = 0;
            gEndWallHits      = 0;
            gLineCrossSnapped = false;
            gLineCrossHits    = 0;
            gHadLinePrev      = false;
            gPrevLinePos      = 0.0f;

            if ((st.flags & FLAG_PICKUP_F0_LOCK) != 0U) {
                gPickupF0Usable = cfg::S3_PICKUP_F0_LOCK_EN && (gTof[0].value >= 180);
                if (!gPickupF0Usable && cfg::S3_PICKUP_F0_LOCK_EN) {
                    Console.printf("[S3] Note: lowered arm in F0 beam (F0=%d mm) -> precision encoder capture\r\n",
                                   gTof[0].value);
                }
            } else {
                gPickupF0Usable = false;
            }

            gState = St::EXEC_DRIVE;
            Console.printf("[S3] STEP %d/%d: %s (FWD %.0f mm @ %+.0f deg%s)\r\n",
                           idx + 1, gStepCount, st.label, gStepTargetMm, st.arg2,
                           (gUseLine && ((st.flags & FLAG_FOLLOW_LINE) != 0U)) ? " +LINE" : "");
            break;
        }

        case StepKind::DRIVE_REV: {
            gTargetYawDeg     = stepWorldYaw(st.arg2);
            gStepStartOdomMm  = odomMm();
            gStepTargetMm     = ((st.flags & FLAG_USE_LAST_PICKUP) != 0U) ? gLastPickupDriveMm : st.arg1;
            gStepNominalMm    = gStepTargetMm;
            gRevLiftTriggered = false;
            gState            = St::EXEC_DRIVE;
            Console.printf("[S3] STEP %d/%d: %s (REV %.0f mm @ %+.0f deg)\r\n",
                           idx + 1, gStepCount, st.label, gStepTargetMm, st.arg2);
            break;
        }

        case StepKind::SERVO_MOVE: {
            stopDriveImmediate();
            if (st.arg1 >= 0.0f) {
                hal::gripper::moveTo(hal::gripper::Servo::Grip, st.arg1);
            }
            if (st.arg2 >= 0.0f) {
                hal::gripper::moveTo(hal::gripper::Servo::Lift, st.arg2);
            }
            gServoReached = false;
            gServoDoneMs  = now;
            gState        = St::EXEC_SERVO;
            Console.printf("[S3] STEP %d/%d: %s (grip=%.0f lift=%.0f)\r\n",
                           idx + 1, gStepCount, st.label, st.arg1, st.arg2);
            break;
        }
    }
}

void advanceStep(uint32_t now) {
    ++gStepIdx;
    beginStep(gStepIdx, now);
}

void driveTurnPid(float targetYawDeg, float yawDeg, float dt, bool& done) {
    float err = wrap180(targetYawDeg - yawDeg);
    done = false;

    if (fabsf(err) <= cfg::S3_TURN_TOL_DEG && fabsf(gYawRateDps) < 25.0f) {
        ++gSettleCount;
        gTurnErrInt = 0.0f;
        stopDriveImmediate();
        if (gSettleCount >= 3U) {
            done = true;
        }
        gTurnPrevErr = err;
        return;
    }
    gSettleCount = 0;

    if (err * gTurnPrevErr < 0.0f) {
        gTurnErrInt = 0.0f;
    }
    gTurnPrevErr = err;

    if (fabsf(err) < 20.0f) {
        gTurnErrInt = clampf(gTurnErrInt + err * dt, -8.0f, 8.0f);
    } else {
        gTurnErrInt = 0.0f;
    }

    float pid = cfg::S3_TURN_KP * err + cfg::S3_TURN_KI * gTurnErrInt - cfg::S3_TURN_KD * gYawRateDps;
    if (fabsf(pid) < 3.5f) {
        stopDriveImmediate();
        return;
    }

    float dir = (pid > 0.0f) ? 1.0f : -1.0f;
    float pwm = clampf(cfg::S3_TURN_BASE_PWM + fabsf(pid) * 0.45f,
                       cfg::S3_TURN_BASE_PWM, cfg::S3_TURN_MAX_PWM);
    gTgtL = -dir * pwm;
    gTgtR =  dir * pwm;
}

// Hybrid straight PID drive: layers bounded line-centroid heading offset (+/-16 deg) onto gyro PID
// so the robot tracks black lines tightly while gyro + adaptive trim guarantee zero spin-out!
void driveStraightPid(float remainingMm, float dir, bool gentleSpeed, float lineHeadOffsetDeg,
                      float yawDeg, float dt) {
    float topPwm = gentleSpeed ? cfg::S3_PICKUP_PWM : cfg::S3_DRIVE_PWM;
    float frac   = clampf(remainingMm / 120.0f, 0.0f, 1.0f);
    float base   = cfg::S3_APPROACH_PWM + frac * (topPwm - cfg::S3_APPROACH_PWM);

    float desiredYaw = wrap180(gTargetYawDeg + lineHeadOffsetDeg);
    float errDeg     = wrap180(desiredYaw - yawDeg);
    if (dir > 0.0f && fabsf(lineHeadOffsetDeg) < 3.0f && fabsf(errDeg) < 12.0f) {
        gDriveTrimPwm = clampf(gDriveTrimPwm + cfg::S3_KI_HEADING * errDeg * dt, -14.0f, 14.0f);
    }

    float steer = clampf(cfg::S3_KP_HEADING * errDeg - cfg::S3_KD_HEADING * gYawRateDps + dir * gDriveTrimPwm,
                         -cfg::S3_STEER_MAX_PWM, cfg::S3_STEER_MAX_PWM);

    if (dir > 0.0f) {
        float lCmd = base - steer;
        float rCmd = base + steer;
        float minC = (lCmd < rCmd) ? lCmd : rCmd;
        if (minC < cfg::S3_MIN_MOVE_PWM) {
            float lift = cfg::S3_MIN_MOVE_PWM - minC;
            lCmd += lift;
            rCmd += lift;
        }
        gTgtL = clampf(lCmd, cfg::S3_MIN_MOVE_PWM, 225.0f);
        gTgtR = clampf(rCmd, cfg::S3_MIN_MOVE_PWM, 225.0f);
    } else {
        float lMag = base + steer;
        float rMag = base - steer;
        float minM = (lMag < rMag) ? lMag : rMag;
        if (minM < cfg::S3_MIN_MOVE_PWM) {
            float lift = cfg::S3_MIN_MOVE_PWM - minM;
            lMag += lift;
            rMag += lift;
        }
        gTgtL = -clampf(lMag, cfg::S3_MIN_MOVE_PWM, 225.0f);
        gTgtR = -clampf(rMag, cfg::S3_MIN_MOVE_PWM, 225.0f);
    }
}

void printStatusLog(float yawDeg) {
    const char* lbl = (gStepIdx < gStepCount) ? gSteps[gStepIdx].label : "DONE";
    float trav = fabsf(odomMm() - gStepStartOdomMm);
    Console.printf("S3 %-9s | [%2d/%2d %-16s] | d=%4.0f/%4.0f | F0 %4d | LP %+5d b=%u%s | YAW %+6.1f/%+6.1f | PWM %+4d/%+4d\r\n",
                   stateName(),
                   gStepIdx + 1, gStepCount, lbl,
                   trav, gStepTargetMm,
                   gTof[0].value,
                   gLine.pos, gLine.blackCount,
                   gLine.atCross ? "X" : (gLine.leftBranch ? "L" : (gLine.rightBranch ? "R" : ".")),
                   yawDeg, gTargetYawDeg,
                   static_cast<int>(lroundf(gAppL)), static_cast<int>(lroundf(gAppR)));
}

bool isDriveState(St s) {
    return s == St::EXEC_TURN || s == St::EXEC_DRIVE;
}

}  // namespace

void begin() {
    for (uint8_t i = 0; i < TOF_COUNT; ++i) {
        gTof[i].reset();
        gRawTof[i] = cfg::S1_TOF_MAX_MM;
    }
    gUseLine   = cfg::S3_USE_LINE_DEFAULT;
    gState     = St::IDLE;
    gCompleted = false;
    gStepCount = 0;
    gStepIdx   = 0;
    gTgtL = gTgtR = gAppL = gAppR = 0.0f;
}

bool active() {
    return gState != St::IDLE;
}

bool completed() {
    return gCompleted;
}

void clearCompleted() {
    gCompleted = false;
}

void setUseLine(bool enable) {
    gUseLine = enable;
    Console.printf("[S3] Guidance mode -> %s\r\n",
                   gUseLine ? "LINE + GYRO/ENC (hybrid line following & cross-snap)"
                            : "PURE ENC + GYRO/TOF (line sensor bypassed)");
}

bool useLine() {
    return gUseLine;
}

const char* stateName() {
    switch (gState) {
        case St::IDLE:           return "IDLE";
        case St::CALIB:          return "CALIB";
        case St::ARMED:          return "ARMED";
        case St::EXEC_SETTLE:    return "SETTLE";
        case St::EXEC_TURN:      return "TURN";
        case St::EXEC_POST_TURN: return "POST_TURN";
        case St::EXEC_DRIVE:     return "DRIVE";
        case St::EXEC_SERVO:     return "SERVO";
        default:                 return "?";
    }
}

void printPlan() {
    cal::printSection3Plan(cal::clues());
    Console.printf("  Guidance Mode: %s (change via 's3mode line' / 's3mode enc')\r\n",
                   gUseLine ? "HYBRID LINE + GYRO/ENC" : "PURE ENC + GYRO/TOF");
    if (!buildMissionPlan(false, false)) {
        Console.printf("[S3] Cannot plan route: save valid clues first (run S2 or 'clues B G R L').\r\n");
        return;
    }

    float boxX = (cfg::S3_CENTER_X_MM - cfg::S3_BOARD_COL_PITCH_MM) +
                 static_cast<float>(gTargetBoardC) * cfg::S3_BOARD_COL_PITCH_MM;
    float boxY = cfg::S3_BOARD_ROW0_Y_MM +
                 static_cast<float>(gTargetBoardR) * cfg::S3_BOARD_ROW_PITCH_MM;
    float spineX = (gTargetBoardC == 2) ? cfg::S3_BOARD_SPINE_R_X_MM : cfg::S3_BOARD_SPINE_L_X_MM;

    Console.printf("  Target Cell: #%u (board r=%d c=%d -> box center x=%.0f y=%.0f mm, spine x=%.0f)%s\r\n",
                   gTargetCell, gTargetBoardR, gTargetBoardC, boxX, boxY, spineX,
                   gFallbackCell ? " [FALLBACK]" : "");
    Console.printf("  Planned Grid-Line Steps (%d total):\r\n", gStepCount);
    for (int i = 0; i < gStepCount; ++i) {
        const Step& s = gSteps[i];
        const char* k = (s.kind == StepKind::SETTLE) ? "SETTLE" :
                        (s.kind == StepKind::TURN) ? "TURN  " :
                        (s.kind == StepKind::DRIVE_FWD) ? "FWD   " :
                        (s.kind == StepKind::DRIVE_REV) ? "REV   " : "SERVO ";
        const char* lf = ((s.flags & FLAG_STOP_CROSS) != 0U) ? " [LINE+X]" :
                         ((s.flags & FLAG_STOP_LEFT_T) != 0U) ? " [LINE+L]" :
                         ((s.flags & FLAG_STOP_RIGHT_T) != 0U) ? " [LINE+R]" :
                         ((s.flags & FLAG_FOLLOW_LINE) != 0U) ? " [LINE]" : "";
        Console.printf("    %2d. %s %-18s a1=%+6.1f a2=%+6.1f%s\r\n",
                       i + 1, k, s.label, s.arg1, s.arg2, lf);
    }
}

void requestStartStandalone(bool fromCross) {
    if (gState != St::IDLE) {
        return;
    }
    if (!cal::clues().valid) {
        Console.printf("[S3] REFUSED: no valid Section 2 clues in NVS! Run S2 or set via 'clues B G R L'.\r\n");
        hal::ui::setRgb(50, 0, 0);
        return;
    }
    if (!hal::sensors::imu::begin()) {
        delay(20);
        (void)hal::sensors::imu::begin();
    }
    if (hal::sensors::tof::countPresent() < TOF_COUNT) {
        (void)hal::sensors::tof::begin();
        (void)hal::sensors::color::begin();
    }
    if (!hal::sensors::imu::present() || !hal::sensors::tof::present(0)) {
        Console.printf("[S3] REFUSED: IMU/F0 missing\r\n");
        hal::ui::setRgb(50, 0, 0);
        return;
    }

    gStartFromCross    = fromCross;
    gFromMazeHandoff   = false;
    gIsPickupTest      = false;
    gPickupPieceDistMm = cfg::S3_PICKUP_OFFSET_X_MM;
    if (!buildMissionPlan(fromCross, false)) {
        Console.printf("[S3] REFUSED: could not build Section 3 route from clues!\r\n");
        hal::ui::setRgb(50, 0, 0);
        return;
    }

    for (uint8_t i = 0; i < TOF_COUNT; ++i) {
        gTof[i].reset();
        gRawTof[i] = cfg::S1_TOF_MAX_MM;
    }
    gCompleted        = false;
    gDriveTrimPwm     = 0.0f;
    gEntryYMeasuredMm = cfg::S3_ENTRY_Y_MM;
    gTgtL = gTgtR = gAppL = gAppR = 0.0f;

    uint32_t now = millis();
    gCalSumZ    = 0;
    gCalCount   = 0;
    gStateT0    = now;
    gLastTickMs = now;
    gLastLogMs  = now;
    gState      = St::CALIB;
    hal::ui::setRgb(50, 40, 0);
    cal::printSection3Plan(cal::clues());
    Console.printf("[S3] START (%s | mode=%s): hold still, zeroing gyro...\r\n",
                   fromCross ? "PICKUP CROSS facing +Y" : "RED DOORWAY facing +X",
                   gUseLine ? "LINE+GYRO" : "ENC+GYRO");
}

void requestStartPickupTest(bool isCyl, float distMm) {
    if (gState != St::IDLE) {
        return;
    }
    if (!hal::sensors::imu::begin()) {
        delay(20);
        (void)hal::sensors::imu::begin();
    }
    if (hal::sensors::tof::countPresent() < TOF_COUNT) {
        (void)hal::sensors::tof::begin();
        (void)hal::sensors::color::begin();
    }
    if (!hal::sensors::imu::present() || !hal::sensors::tof::present(0)) {
        Console.printf("[S3] REFUSED: IMU/F0 missing\r\n");
        hal::ui::setRgb(50, 0, 0);
        return;
    }

    gStepCount         = 0;
    gStepIdx           = 0;
    gStartFromCross    = false;
    gFromMazeHandoff   = false;
    gIsPickupTest      = true;
    gDecoded           = cal::Section3Plan{};
    gDecoded.valid     = true;
    gDecoded.isBlueClan = isCyl;
    gTargetCell        = 0;
    gPickupPieceDistMm = (distMm > 0.0f) ? distMm : cfg::S3_PICKUP_OFFSET_X_MM;

    const float closeDeg = isCyl ? cfg::GRIP_CLOSE_CYL : cfg::GRIP_CLOSE_CUBE;

    pushStep(StepKind::SERVO_MOVE, cfg::GRIP_OPEN, cfg::LIFT_STOWED, 150.0f, FLAG_NONE, "SERVO_INIT_STOW");
    pushStep(StepKind::SETTLE, 120.0f, 0.0f, 0.0f, FLAG_NONE, "TOF_SETTLE");
    pushStep(StepKind::SERVO_MOVE, cfg::GRIP_OPEN, cfg::LIFT_PICKUP, cfg::S3_SERVO_SETTLE_MS,
             FLAG_NONE, "LOWER_FOR_PICKUP");

    float nomDrive = distMm - cfg::S3_GRIP_REACH_MM;
    if (distMm > 0.0f && nomDrive > 5.0f) {
        pushStep(StepKind::DRIVE_FWD, nomDrive, 0.0f, 0.0f, FLAG_PICKUP_F0_LOCK, "APPROACH_PIECE");
    }

    pushStep(StepKind::SERVO_MOVE, closeDeg, -1.0f, cfg::S3_SERVO_SETTLE_MS, FLAG_NONE, "CLOSE_JAWS");
    pushStep(StepKind::SERVO_MOVE, -1.0f, cfg::LIFT_CARRY, 350.0f, FLAG_NONE, "LIFT_CARRY");

    if (distMm > 0.0f && nomDrive > 5.0f) {
        pushStep(StepKind::DRIVE_REV, nomDrive, 0.0f, 0.0f, FLAG_USE_LAST_PICKUP, "CARRY_BACK");
    }
    pushStep(StepKind::SETTLE, 1500.0f, 0.0f, 0.0f, FLAG_NONE, "HOLD_CHECK");
    pushStep(StepKind::SERVO_MOVE, -1.0f, cfg::LIFT_PICKUP, 250.0f, FLAG_NONE, "LOWER_TO_PLACE");
    pushStep(StepKind::SERVO_MOVE, cfg::GRIP_OPEN, -1.0f, cfg::S3_SERVO_SETTLE_MS, FLAG_NONE, "OPEN_RELEASE");
    if (distMm > 0.0f && nomDrive > 5.0f) {
        pushStep(StepKind::DRIVE_REV, 105.0f, 0.0f, 0.0f, FLAG_NONE, "BACK_OFF_PIECE");
    }
    pushStep(StepKind::SERVO_MOVE, cfg::GRIP_OPEN, cfg::LIFT_STOWED, 250.0f, FLAG_NONE, "STOW_LIFT");

    for (uint8_t i = 0; i < TOF_COUNT; ++i) {
        gTof[i].reset();
        gRawTof[i] = cfg::S1_TOF_MAX_MM;
    }
    gCompleted         = false;
    gDriveTrimPwm      = 0.0f;
    gLastPickupDriveMm = (nomDrive > 0.0f) ? nomDrive : 0.0f;
    gTgtL = gTgtR = gAppL = gAppR = 0.0f;

    uint32_t now = millis();
    gCalSumZ    = 0;
    gCalCount   = 0;
    gStateT0    = now;
    gLastTickMs = now;
    gLastLogMs  = now;
    gState      = St::CALIB;
    hal::ui::setRgb(50, 40, 0);
    Console.printf("[PICKTEST] %s | piece dist=%.0f mm (drive=%.0f mm, reach=%.0f mm, close=%.0f deg)\r\n",
                   isCyl ? "BLUE CYLINDER" : "GREEN CUBE",
                   distMm, (nomDrive > 0.0f) ? nomDrive : 0.0f, cfg::S3_GRIP_REACH_MM, closeDeg);
    Console.printf("[PICKTEST] Hold still, zeroing gyro...\r\n");
}

void startFromMaze() {
    if (gState != St::IDLE) {
        return;
    }
    gStartFromCross    = false;
    gFromMazeHandoff   = true;
    gIsPickupTest      = false;
    gPickupPieceDistMm = cfg::S3_PICKUP_OFFSET_X_MM;
    if (!buildMissionPlan(false, true)) {
        Console.printf("[S3] HANDOFF FAILED: invalid clues or route!\r\n");
        hal::ui::setRgb(50, 0, 0);
        return;
    }

    for (uint8_t i = 0; i < TOF_COUNT; ++i) {
        gTof[i].reset();
        gRawTof[i] = cfg::S1_TOF_MAX_MM;
    }
    gCompleted        = false;
    gDriveTrimPwm     = 0.0f;
    gEntryYMeasuredMm = cfg::S3_ENTRY_Y_MM;
    gTgtL = gTgtR = gAppL = gAppR = 0.0f;

    hal::sensors::imu::resetYaw();
    gRefYawDeg  = 0.0f;
    gPrevYawDeg = 0.0f;
    gYawRateDps = 0.0f;

    uint32_t now = millis();
    gRunT0      = now;
    gStateT0    = now;
    gLastTickMs = now;
    gLastLogMs  = now;
    hal::ui::setRgb(0, 50, 0);
    Console.printf("[S3] HANDOFF from S2 Maze (mode=%s): %d steps for %s -> Cell #%u!\r\n",
                   gUseLine ? "LINE+GYRO" : "ENC+GYRO",
                   gStepCount,
                   gDecoded.isBlueClan ? "BLUE CYLINDER" : "GREEN CUBE",
                   gTargetCell);
    beginStep(0, now);
}

void requestStop(const char* why) {
    stopDriveImmediate();
    hal::ui::setRgb(50, 0, 0);
    Console.printf("[S3] STOP (%s) -> IDLE at step %d/%d\r\n",
                   (why != nullptr) ? why : "stop", gStepIdx + 1, gStepCount);
    gState = St::IDLE;
}

void update() {
    uint32_t now = millis();

    // 1. Instant Serial E-stop while active
    if (active()) {
        while (Console.available() > 0) {
            int ch = Console.read();
            if (ch == 's' || ch == 'S') {
                requestStop("serial");
                return;
            }
        }
    }

    if (gState == St::IDLE) {
        return;
    }

    // 2. CALIB (500 ms non-blocking gyro-Z zeroing)
    if (gState == St::CALIB) {
        int16_t a[3] = {};
        int16_t g[3] = {};
        if (hal::sensors::imu::readRaw(a, g, nullptr)) {
            gCalSumZ += g[2];
            ++gCalCount;
        }
        if (now - gStateT0 >= cfg::S1_GYRO_ZERO_MS) {
            if (gCalCount < 30U) {
                requestStop("imu read fail");
                return;
            }
            float meanZ = static_cast<float>(gCalSumZ) / static_cast<float>(gCalCount);
            hal::sensors::imu::setGyroBiasZ(meanZ);
            hal::sensors::imu::resetYaw();
            gRefYawDeg  = gStartFromCross ? -90.0f : 0.0f;
            gPrevYawDeg = 0.0f;
            gYawRateDps = 0.0f;
            gStateT0    = now;
            gLastTickMs = now;
            gState      = St::ARMED;
            hal::ui::setRgb(0, 50, 0);
            Console.printf("[S3] ARMED: hands clear (1.5 s) [biasZ=%.2f, n=%lu]\r\n",
                           meanZ, static_cast<unsigned long>(gCalCount));
        }
        return;
    }

    // 3. 50 Hz control tick
    if (now - gLastTickMs < cfg::S3_LOOP_MS) {
        return;
    }
    float dt = clampf(static_cast<float>(now - gLastTickMs) / 1000.0f, 0.001f, 0.1f);
    gLastTickMs = now;

    pollAllTof();
    if (gUseLine) {
        gLine = hal::sensors::line::readState();
    }
    float yawDeg = hal::sensors::imu::updateYaw();
    float instRate = wrap180(yawDeg - gPrevYawDeg) / dt;
    gYawRateDps = 0.5f * gYawRateDps + 0.5f * instRate;
    gPrevYawDeg = yawDeg;

    if (gState != St::ARMED && (now - gRunT0 > cfg::S3_MAX_RUN_MS)) {
        requestStop("max run time");
        return;
    }

    // 4. ARMED (1.5 s hand clearance)
    if (gState == St::ARMED) {
        if (now - gStateT0 >= cfg::S1_HAND_CLEAR_MS) {
            hal::sensors::imu::resetYaw();
            gRefYawDeg  = gStartFromCross ? -90.0f : 0.0f;
            gPrevYawDeg = 0.0f;
            gYawRateDps = 0.0f;
            gRunT0      = now;
            Console.printf("[S3] GO! Executing %d steps (%s -> Cell #%u, mode=%s)...\r\n",
                           gStepCount,
                           gDecoded.isBlueClan ? "BLUE CYLINDER" : "GREEN CUBE",
                           gTargetCell,
                           gUseLine ? "LINE+GYRO" : "ENC+GYRO");
            beginStep(0, now);
        }
        return;
    }

    // 5. Execute active primitive step
    if (gStepIdx >= gStepCount) {
        advanceStep(now);
        return;
    }
    const Step& st = gSteps[gStepIdx];

    if (gState == St::EXEC_SETTLE) {
        stopDriveImmediate();
        if (now - gStateT0 >= static_cast<uint32_t>(lroundf(st.arg1))) {
            advanceStep(now);
        }
        return;
    } else if (gState == St::EXEC_SERVO) {
        stopDriveImmediate();
        bool moving = hal::gripper::isMoving(hal::gripper::Servo::Grip) ||
                      hal::gripper::isMoving(hal::gripper::Servo::Lift);
        if (!moving) {
            if (!gServoReached) {
                gServoReached = true;
                gServoDoneMs  = now;
            }
            if (now - gServoDoneMs >= static_cast<uint32_t>(lroundf(st.arg3))) {
                advanceStep(now);
                return;
            }
        }
        if (now - gStateT0 > 3500UL) {
            Console.printf("[S3] WARN: servo step timeout (%s), continuing\r\n", st.label);
            advanceStep(now);
            return;
        }
        return;
    } else if (gState == St::EXEC_TURN) {
        bool done = false;
        driveTurnPid(gTargetYawDeg, yawDeg, dt, done);
        if (done || (now - gStateT0 > cfg::S3_TURN_TIMEOUT_MS)) {
            stopDriveImmediate();
            gStateT0 = now;
            gState   = St::EXEC_POST_TURN;
            return;
        }
    } else if (gState == St::EXEC_POST_TURN) {
        stopDriveImmediate();
        if (now - gStateT0 >= cfg::S3_POST_TURN_MS) {
            advanceStep(now);
        }
        return;
    } else if (gState == St::EXEC_DRIVE) {
        const bool isRev = (st.kind == StepKind::DRIVE_REV);
        const float dir  = isRev ? -1.0f : 1.0f;
        float travelled  = dir * (odomMm() - gStepStartOdomMm);
        if (travelled < 0.0f) travelled = 0.0f;

        // Hybrid Line-Following heading offset (only when active, forward, on a clean single line, not on a cross)
        float lineHeadOffsetDeg = 0.0f;
        if (gUseLine && !isRev && ((st.flags & FLAG_FOLLOW_LINE) != 0U)) {
            if (gLine.onLine && !gLine.atCross && !gLine.leftBranch && !gLine.rightBranch) {
                float posNorm = static_cast<float>(gLine.pos) / 1000.0f;  // -3.5..+3.5
                float dPos    = gHadLinePrev ? ((posNorm - gPrevLinePos) / dt) : 0.0f;
                gPrevLinePos  = posNorm;
                gHadLinePrev  = true;
                // Negative pos (line under left sensors) -> steer LEFT (+deg)
                lineHeadOffsetDeg = clampf(-cfg::S3_LINE_KP_DEG * posNorm - cfg::S3_LINE_KD_DEG * dPos,
                                           -cfg::S3_LINE_MAX_OFFSET_DEG,
                                            cfg::S3_LINE_MAX_OFFSET_DEG);
            } else {
                gHadLinePrev = false;
            }

            // Intersection / T-branch longitudinal snap (gated to +/-S3_LINE_CROSS_WIN_MM around expected sensor arrival!)
            bool wantCross  = ((st.flags & FLAG_STOP_CROSS) != 0U);
            bool wantLeftT  = ((st.flags & FLAG_STOP_LEFT_T) != 0U);
            bool wantRightT = ((st.flags & FLAG_STOP_RIGHT_T) != 0U);
            if ((wantCross || wantLeftT || wantRightT) && !gLineCrossSnapped) {
                float expSensorMm = gStepNominalMm - cfg::LINE_SENSOR_FWD_MM;
                float minWin = (expSensorMm - cfg::S3_LINE_CROSS_WIN_MM > 25.0f)
                                   ? (expSensorMm - cfg::S3_LINE_CROSS_WIN_MM)
                                   : 25.0f;
                float maxWin = expSensorMm + cfg::S3_LINE_CROSS_WIN_MM;
                if (travelled >= minWin && travelled <= maxWin) {
                    bool hit = (wantCross  && gLine.atCross) ||
                               (wantLeftT  && (gLine.leftBranch || gLine.atCross)) ||
                               (wantRightT && (gLine.rightBranch || gLine.atCross));
                    if (hit) {
                        if (++gLineCrossHits >= 2U) {
                            gLineCrossSnapped = true;
                            float oldTgt = gStepTargetMm;
                            gStepTargetMm = travelled + cfg::LINE_SENSOR_FWD_MM;
                            Console.printf("[S3] LINE-SNAP (%s) at trav=%.0f mm -> axle tgt=%.0f (was %.0f)\r\n",
                                           st.label, travelled, gStepTargetMm, oldTgt);
                        }
                    } else {
                        gLineCrossHits = 0;
                    }
                }
            }
        }

        // Feature A: Entry wall-snap (bottom outer wall via R-90 -> y; right outer wall via F0 -> exact x=610)
        if (!isRev && (st.flags & FLAG_SNAP_ENTRY) != 0U) {
            int16_t rMm = gTof[4].value;
            if (travelled >= 60.0f && rMm >= 70 && rMm <= 230) {
                gEntryYAccMm += static_cast<float>(rMm) + 75.0f;
                ++gEntryYCount;
            }
            if (!gEntryXLocked && !gLineCrossSnapped && travelled >= 180.0f) {
                float xEst = gStepStartXMm + travelled;
                float expF0 = (cfg::S3_ARENA_W_MM - xEst) - 80.0f;
                int16_t f0 = gTof[0].value;
                if (f0 >= 420 && f0 <= 850 && fabsf(static_cast<float>(f0) - expF0) <= 130.0f) {
                    if (++gEntryXHits >= 3U) {
                        float xReal = cfg::S3_ARENA_W_MM - 80.0f - static_cast<float>(f0);
                        float remToCenter = cfg::S3_CENTER_X_MM - xReal;
                        if (remToCenter >= -20.0f && remToCenter <= 320.0f) {
                            gStepTargetMm  = travelled + clampf(remToCenter, 0.0f, 320.0f);
                            gStepNominalMm = gStepTargetMm;
                            gEntryXLocked  = true;
                            Console.printf("[S3] ENTRY X-LOCK: F0=%d mm -> x=%.0f -> tot=%.0f mm\r\n",
                                           f0, xReal, gStepTargetMm);
                        }
                    }
                } else {
                    gEntryXHits = 0;
                }
            }
        }

        // Feature A2: Exit climb top-wall snap (gripper stowed -> F0 cleanly sees y=2440 wall; at y=1940, F0=420 mm!)
        if (!isRev && ((st.flags & FLAG_SNAP_TOP_WALL) != 0U) && !gEntryXLocked && !gLineCrossSnapped) {
            float nomRem = gStepNominalMm - travelled;
            if (nomRem >= 40.0f && nomRem <= 340.0f) {
                float expF0 = (cfg::S3_ARENA_H_MM - (cfg::S3_BOARD_LINE_Y0_MM + 3.0f * cfg::S3_BOARD_ROW_PITCH_MM)) - 80.0f + nomRem;
                int16_t f0  = gTof[0].value;
                if (f0 >= 320 && f0 <= 850 && fabsf(static_cast<float>(f0) - expF0) <= 130.0f) {
                    if (++gEntryXHits >= 3U) {
                        float yTopLine = cfg::S3_BOARD_LINE_Y0_MM + 3.0f * cfg::S3_BOARD_ROW_PITCH_MM;  // 1940 mm
                        float yReal    = cfg::S3_ARENA_H_MM - 80.0f - static_cast<float>(f0);
                        float remToTop = clampf(yTopLine - yReal, 0.0f, 380.0f);
                        gStepTargetMm = travelled + remToTop;
                        gEntryXLocked = true;
                        Console.printf("[S3] TOP-WALL Y-LOCK: F0=%d mm -> y=%.0f -> tot=%.0f mm\r\n",
                                       f0, yReal, gStepTargetMm);
                    }
                } else {
                    gEntryXHits = 0;
                }
            }
        }

        // Feature A3: Top exit horizontal snap to x=610 (gripper stowed -> F0 sees far outer wall at 530 mm!)
        if (!isRev && ((st.flags & FLAG_SNAP_EXIT_X) != 0U) && !gEntryXLocked && !gLineCrossSnapped) {
            float nomRem = gStepNominalMm - travelled;
            if (travelled >= 30.0f && nomRem >= 15.0f && nomRem <= 150.0f) {
                float expF0 = (cfg::S3_CENTER_X_MM - 80.0f) + nomRem;  // 530 + nomRem
                int16_t f0  = gTof[0].value;
                if (f0 >= 430 && f0 <= 780 && fabsf(static_cast<float>(f0) - expF0) <= 110.0f) {
                    if (++gEntryXHits >= 3U) {
                        float remToCenter = clampf(static_cast<float>(f0) - (cfg::S3_CENTER_X_MM - 80.0f), 0.0f, 200.0f);
                        gStepTargetMm = travelled + remToCenter;
                        gEntryXLocked = true;
                        Console.printf("[S3] EXIT-X LOCK: F0=%d mm -> rem=%.0f -> tot=%.0f mm\r\n",
                                       f0, remToCenter, gStepTargetMm);
                    }
                } else {
                    gEntryXHits = 0;
                }
            }
        }

        // Feature B: Laser-assisted F0 pickup lock on the 50 mm game piece
        // Requires f0 to have dropped >= 40 mm from start-of-step so a fixed gripper bracket can NEVER false-trigger!
        if (!isRev && (st.flags & FLAG_PICKUP_F0_LOCK) != 0U && gPickupF0Usable && !gPickupF0Locked &&
            travelled >= 45.0f) {
            int16_t f0 = gTof[0].value;
            float expF0 = (gPickupPieceDistMm - travelled) - 80.0f - cfg::S3_PIECE_HALF_MM;
            if (f0 >= cfg::S3_PICKUP_F0_MIN_MM && f0 <= cfg::S3_PICKUP_F0_MAX_MM &&
                f0 <= gPickupF0StartMm - 40 &&
                fabsf(static_cast<float>(f0) - expF0) <= cfg::S3_PICKUP_F0_TOL_MM) {
                if (++gPickupF0Hits >= 2U) {
                    float pieceDistFromAxle = 80.0f + static_cast<float>(f0) + cfg::S3_PIECE_HALF_MM;
                    float remToCapture = clampf(pieceDistFromAxle - cfg::S3_GRIP_REACH_MM, 0.0f, 150.0f);
                    float oldRem = gStepTargetMm - travelled;
                    gStepTargetMm   = travelled + remToCapture;
                    gPickupF0Locked = true;
                    Console.printf("[S3] PICKUP F0-LOCK: F0=%d mm -> rem=%.0f mm (was %.0f mm)\r\n",
                                   f0, remToCapture, oldRem);
                }
            } else {
                gPickupF0Hits = 0;
            }
        }

        // Feature C: Reverse release stow trigger
        if (isRev && st.arg3 > 0.0f && !gRevLiftTriggered && travelled >= st.arg3) {
            gRevLiftTriggered = true;
            hal::gripper::moveTo(hal::gripper::Servo::Lift, cfg::LIFT_STOWED);
            Console.printf("[S3] Clear of placed piece (%.0f mm) -> stowing lift to %.0f deg\r\n",
                           travelled, cfg::LIFT_STOWED);
        }

        // Feature D: Final RED END zone detection (TCS34725 + debounced top-wall F0 guard)
        bool endWallHit = false;
        if (!isRev && (st.flags & FLAG_STOP_RED_END) != 0U) {
            if (travelled >= 100.0f && gTof[0].value <= cfg::S3_END_WALL_STOP_F0_MM) {
                if (++gEndWallHits >= 3U) {
                    endWallHit = true;
                    Console.printf("[S3] END top-wall guard (F0=%d mm) -> stopping in END zone!\r\n", gTof[0].value);
                }
            } else {
                gEndWallHits = 0;
            }
            if (!gEndRedDetected && travelled >= 140.0f && hal::sensors::color::present()) {
                uint16_t c = 0, r = 0, g = 0, b = 0;
                if (hal::sensors::color::read(c, r, g, b)) {
                    const char* cls = hal::sensors::color::classify(c, r, g, b);
                    if (strcmp(cls, "red") == 0) {
                        if (++gEndRedHits >= 2U) {
                            gEndRedDetected = true;
                            float creepTarget = travelled + cfg::S3_END_RED_CREEP_MM;
                            if (creepTarget < gStepTargetMm + 40.0f) {
                                gStepTargetMm = creepTarget;
                            }
                            Console.printf("[S3] RED END ZONE DETECTED (trav=%.0f) -> creeping %.0f mm\r\n",
                                           travelled, cfg::S3_END_RED_CREEP_MM);
                        }
                    } else {
                        gEndRedHits = 0;
                    }
                }
            }
        }

        // General front-wall safety guard (only enabled when gripper is stowed)
        bool frontGuardHit = (!isRev && (st.flags & FLAG_GUARD_FRONT) != 0U && frontSafeMm() < 45);
        if (frontGuardHit) {
            Console.printf("[S3] WARN: front guard triggered (F0=%d mm) on %s at trav=%.0f mm\r\n",
                           frontSafeMm(), st.label, travelled);
        }

        float rem = gStepTargetMm - travelled;
        bool timedOut = (now - gStateT0 > cfg::S3_DRIVE_TIMEOUT_MS);
        if (rem <= 4.0f || endWallHit || frontGuardHit || timedOut) {
            stopDriveImmediate();
            if (timedOut) {
                Console.printf("[S3] WARN: drive timeout on %s (trav=%.0f/%.0f mm)\r\n",
                               st.label, travelled, gStepTargetMm);
            }
            if ((st.flags & FLAG_SNAP_ENTRY) != 0U && gEntryYCount >= 3U) {
                gEntryYMeasuredMm = clampf(gEntryYAccMm / static_cast<float>(gEntryYCount), 170.0f, 270.0f);
                Console.printf("[S3] Entry wall R-90 avg -> y=%.0f mm (n=%u)\r\n",
                               gEntryYMeasuredMm, gEntryYCount);
            }
            if ((st.flags & FLAG_PICKUP_F0_LOCK) != 0U) {
                gLastPickupDriveMm = travelled;
            }
            advanceStep(now);
            return;
        }

        bool gentle = ((st.flags & FLAG_PICKUP_F0_LOCK) != 0U) ||
                      ((st.flags & FLAG_STOP_RED_END) != 0U) || isRev;
        driveStraightPid(rem, dir, gentle, lineHeadOffsetDeg, yawDeg, dt);
    }

    // 6. Apply motor output
    if (isDriveState(gState)) {
        if (gTgtL == 0.0f && gTgtR == 0.0f) {
            stopDriveImmediate();
        } else if (gState == St::EXEC_TURN) {
            gAppL = gTgtL;
            gAppR = gTgtR;
            hal::drive::setMotors(toDuty(gAppL), toDuty(gAppR), cfg::S3_MOTOR_WATCHDOG_MS);
        } else {
            float maxStep = cfg::S3_RAMP_PWM_PER_S * dt;
            auto applyRamp = [maxStep](float cur, float tgt) -> float {
                if (tgt == 0.0f || (cur * tgt < 0.0f)) {
                    return 0.0f;
                }
                if (fabsf(tgt) < fabsf(cur)) {
                    return tgt;
                }
                return rampToward(cur, tgt, maxStep);
            };
            gAppL = applyRamp(gAppL, gTgtL);
            gAppR = applyRamp(gAppR, gTgtR);
            hal::drive::setMotors(toDuty(gAppL), toDuty(gAppR), cfg::S3_MOTOR_WATCHDOG_MS);
        }
    }

    // 7. 4 Hz wireless telemetry
    if (now - gLastLogMs >= cfg::S3_LOG_MS) {
        gLastLogMs = now;
        printStatusLog(yawDeg);
    }
}

}  // namespace section3
