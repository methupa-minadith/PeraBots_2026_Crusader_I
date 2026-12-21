#include "section_maze.h"

#include <Arduino.h>
#include "wifi_serial.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "cal_nvs.h"
#include "hal_drive.h"
#include "hal_sensors.h"
#include "hal_ui.h"
#include "pins.h"
#include "robot_settings.h"

namespace section2 {

namespace {

inline constexpr int kCols  = cfg::S2_MAZE_COLS;           // 9
inline constexpr int kRows  = cfg::S2_MAZE_ROWS;           // 4
inline constexpr int kCells = kCols * kRows;               // 36

// Cardinal directions (matches maze_map.py: 0=N, 1=E, 2=S, 3=W)
inline constexpr uint8_t DIR_N = 0;
inline constexpr uint8_t DIR_E = 1;
inline constexpr uint8_t DIR_S = 2;
inline constexpr uint8_t DIR_W = 3;

inline constexpr int8_t kDCol[4] = { 0,  1,  0, -1};
inline constexpr int8_t kDRow[4] = { 1,  0, -1,  0};

enum class Tile : uint8_t {
    NONE = 0,
    BLUE,
    GREEN,
    RED
};

enum class St {
    IDLE,
    CALIB,
    ARMED,
    ENTER_CELL,
    OBSERVE,
    TURN,
    POST_TURN,
    DRIVE_CELL,
    UNHOOK,
    ALIGN_FRONT,
    SQUARE,
    EXIT_TURN,
    EXIT_DRIVE
};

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

// Maze graph state
int8_t  gWall[kCells][4];     // -1 unknown, 0 open, 1 wall
bool    gVisited[kCells];
Tile    gTile[kCells];
int     gPos          = 0;    // (0, 0)
uint8_t gHeading      = DIR_N;
int     gEndCell      = -1;
int8_t  gExitDoorDir  = -1;

// Shortest path & computed clues
int     gShortPath[kCells];
int     gShortLen     = 0;
uint8_t gClueB        = 0;
uint8_t gClueG        = 0;
uint8_t gClueR        = 0;
uint8_t gClueL        = 0;
bool    gCluesReady   = false;
bool    gCompleted    = false;

// Planned action queue ('L', 'R', 'B', 'F')
inline constexpr int kMaxActions = 96;
char gActions[kMaxActions];
int  gActCount = 0;
int  gActIdx   = 0;

// Runtime state
St        gState          = St::IDLE;
TofFilter gTof[TOF_COUNT];
int16_t   gRawTof[TOF_COUNT] = {
    cfg::S1_TOF_MAX_MM, cfg::S1_TOF_MAX_MM, cfg::S1_TOF_MAX_MM,
    cfg::S1_TOF_MAX_MM, cfg::S1_TOF_MAX_MM
};
float     gRefYawDeg      = 0.0f;  // World yaw corresponding to NORTH (heading 0)
float     gTargetYawDeg   = 0.0f;
float     gPrevYawDeg     = 0.0f;
float     gYawRateDps     = 0.0f;
float     gDriveStartMm   = 0.0f;
float     gDriveTargetMm  = cfg::S2_CELL_SIZE_MM;
float     gSquareStartYaw = 0.0f;
uint8_t   gSettleCount    = 0;

// 4-Layer wall-alignment & drift-correction state
float     gSideTargetMm    = cfg::S2_SIDE_TARGET_MM;
bool      gCorridorLearned = false;
float     gNextCellBiasMm  = 0.0f;
int8_t    gEdgeInitL       = -1;  // -1 unknown, 0 open, 1 wall at start of DRIVE_CELL
int8_t    gEdgeInitR       = -1;
uint8_t   gEdgeDebL        = 0;
uint8_t   gEdgeDebR        = 0;
bool      gEdgeSnapped     = false;

// Continuous side-wall heading drift tracker (zeros gyro drift along parallel walls!)
bool      gWallYawInitL    = false;
bool      gWallYawValidL   = false;
float     gWallYawS0L      = 0.0f;
float     gWallYawDist0L   = 0.0f;
float     gWallYawH0L      = 0.0f;
bool      gWallYawInitR    = false;
bool      gWallYawValidR   = false;
float     gWallYawS0R      = 0.0f;
float     gWallYawDist0R   = 0.0f;
float     gWallYawH0R      = 0.0f;

// Continuous PID turn & front-wall align state
float     gTurnErrInt      = 0.0f;
float     gTurnPrevErr     = 0.0f;
float     gUturnForcedDir  = 0.0f;  // +1 = force CCW (left), -1 = force CW (right), 0 = normal shortest
float     gDriveTrimPwm    = 0.0f;  // Adaptive L/R motor balance trim (persists across cells!)
float     gAlignErrInt     = 0.0f;
float     gAlignTargetF0Mm = cfg::S2_FRONT_STOP_MM;
bool      gTurnBackedOff   = false;

// Pulse helper for SQUARE
bool      gAlignPulsing    = false;
uint32_t  gAlignSubT0      = 0;
uint32_t  gAlignPulseDurMs = 0;
float     gAlignDir        = 0.0f;
uint8_t   gAlignPulses     = 0;

// Rigifoam static-friction stall-break booster & corner-unhook state
float     gStallRefMm      = 0.0f;
uint32_t  gStallRefMs      = 0;
float     gStallBoost      = 0.0f;
float     gUnhookSteer     = 0.0f;  // +ve = pinched on left -> swing nose right while backing up
uint8_t   gUnhookCount     = 0;

// Approach color latching (catches tile even if TCS34725 is slightly offset from axle)
Tile      gApproachTile   = Tile::NONE;
uint8_t   gApproachHits   = 0;
Tile      gLastRawTile    = Tile::NONE;
uint8_t   gColorDiv       = 0;

// Timers & gyro calibration
uint32_t gLastTickMs = 0;
uint32_t gLastLogMs  = 0;
uint32_t gStateT0    = 0;
uint32_t gRunT0      = 0;
int64_t  gCalSumZ    = 0;
uint32_t gCalCount   = 0;

// Applied / target PWM (0..255 scale)
float gTgtL = 0.0f;
float gTgtR = 0.0f;
float gAppL = 0.0f;
float gAppR = 0.0f;

// ============================================================================
// Helpers
// ============================================================================
int cellIdx(int c, int r) { return r * kCols + c; }
int cellCol(int idx)      { return idx % kCols; }
int cellRow(int idx)      { return idx / kCols; }

bool inBounds(int c, int r) {
    return c >= 0 && c < kCols && r >= 0 && r < kRows;
}

int neighborCell(int idx, uint8_t d) {
    int nc = cellCol(idx) + kDCol[d];
    int nr = cellRow(idx) + kDRow[d];
    return inBounds(nc, nr) ? cellIdx(nc, nr) : -1;
}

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

int16_t toDuty(float pwm255) {
    return static_cast<int16_t>(lroundf(pwm255 * 1023.0f / 255.0f));
}

float rampToward(float cur, float tgt, float maxStep) {
    float diff = tgt - cur;
    if (fabsf(diff) <= maxStep) {
        return tgt;
    }
    return cur + ((diff > 0.0f) ? maxStep : -maxStep);
}

float odomMm() {
    float avgCounts = static_cast<float>(hal::drive::encLeft() + hal::drive::encRight()) * 0.5f;
    return avgCounts / cfg::COUNTS_PER_MM;
}

// Heading 0=N -> ref, 1=E -> ref-90 (CW), 2=S -> ref-180, 3=W -> ref+90 (CCW)
float headingTargetYaw(uint8_t h) {
    return wrap180(gRefYawDeg - static_cast<float>(h) * 90.0f);
}

void setWall(int idx, uint8_t d, bool isWall) {
    int8_t v = isWall ? 1 : 0;
    gWall[idx][d] = v;
    int nb = neighborCell(idx, d);
    if (nb >= 0) {
        gWall[nb][(d + 2U) & 3U] = v;
    }
}

void resetMazeGraph() {
    for (int i = 0; i < kCells; ++i) {
        for (uint8_t d = 0; d < 4; ++d) {
            gWall[i][d] = -1;
        }
        gVisited[i] = false;
        gTile[i]    = Tile::NONE;
    }
    // Outer boundary walls (kept closed for BFS so robot stays inside 9x4)
    for (int c = 0; c < kCols; ++c) {
        gWall[cellIdx(c, 0)][DIR_S]         = 1;
        gWall[cellIdx(c, kRows - 1)][DIR_N] = 1;
    }
    for (int r = 0; r < kRows; ++r) {
        gWall[cellIdx(0, r)][DIR_W]         = 1;
        gWall[cellIdx(kCols - 1, r)][DIR_E] = 1;
    }

    gPos             = cellIdx(0, 0);
    gHeading         = DIR_N;
    gEndCell         = -1;
    gExitDoorDir     = -1;
    gShortLen        = 0;
    gCluesReady      = false;
    gActCount        = 0;
    gActIdx          = 0;
    gSideTargetMm    = cfg::S2_SIDE_TARGET_MM;
    gCorridorLearned = false;
    gNextCellBiasMm  = 0.0f;
    gDriveTrimPwm    = 0.0f;
    gTurnBackedOff   = false;
    gStallBoost      = 0.0f;
}

void pollAllTof() {
    for (uint8_t i = 0; i < TOF_COUNT; ++i) {
        if (!hal::sensors::tof::present(i)) {
            gTof[i].value = cfg::S1_TOF_MAX_MM;
            gRawTof[i]    = cfg::S1_TOF_MAX_MM;
            continue;
        }
        int16_t mm = 0;
        if (!hal::sensors::tof::poll(i, mm)) {
            continue;
        }
        if (mm <= 0) {
            continue;
        }
        int16_t clamped = (mm > cfg::S1_TOF_MAX_MM) ? cfg::S1_TOF_MAX_MM : mm;
        gRawTof[i] = clamped;
        gTof[i].push(clamped);
    }
}

// Zero-lag conservative front distance (prevents 3-sample median lag from hitting dead-front walls!)
int16_t frontSafeMm() {
    return (gRawTof[0] < gTof[0].value) ? gRawTof[0] : gTof[0].value;
}

Tile readFloorTileNow() {
    if (!hal::sensors::color::present()) {
        return Tile::NONE;
    }
    uint16_t c = 0, r = 0, g = 0, b = 0;
    if (!hal::sensors::color::read(c, r, g, b)) {
        return Tile::NONE;
    }
    const char* cls = hal::sensors::color::classify(c, r, g, b);
    if (strcmp(cls, "blue") == 0)  return Tile::BLUE;
    if (strcmp(cls, "green") == 0) return Tile::GREEN;
    if (strcmp(cls, "red") == 0)   return Tile::RED;
    return Tile::NONE;
}

void sampleApproachColor() {
    ++gColorDiv;
    if (gColorDiv < 3U) {  // ~16 Hz
        return;
    }
    gColorDiv = 0;
    Tile t = readFloorTileNow();
    if (t != Tile::NONE && t == gLastRawTile) {
        if (gApproachHits < 20) ++gApproachHits;
        if (gApproachHits >= 2 && gApproachTile == Tile::NONE) {
            gApproachTile = t;
        }
    } else {
        gLastRawTile  = t;
        gApproachHits = (t != Tile::NONE) ? 1 : 0;
    }
}

// ============================================================================
// BFS Exploration & Shortest-Path Clue Computation
// ============================================================================
void bfsFrom(int src, int dist[kCells], int parent[kCells], bool allowUnvisitedGoal) {
    for (int i = 0; i < kCells; ++i) {
        dist[i]   = -1;
        parent[i] = -1;
    }
    int q[kCells];
    int head = 0, tail = 0;
    dist[src] = 0;
    q[tail++] = src;

    while (head < tail) {
        int c = q[head++];
        // During exploration, do not expand PAST an unvisited frontier cell
        if (allowUnvisitedGoal && c != src && !gVisited[c]) {
            continue;
        }
        for (uint8_t d = 0; d < 4; ++d) {
            if (gWall[c][d] == 0) {
                int nb = neighborCell(c, d);
                if (nb >= 0 && dist[nb] < 0) {
                    if (!allowUnvisitedGoal && !gVisited[nb]) {
                        continue;
                    }
                    dist[nb]   = dist[c] + 1;
                    parent[nb] = c;
                    q[tail++]  = nb;
                }
            }
        }
    }
}

int buildPath(const int parent[kCells], int target, int outPath[kCells]) {
    int len = 0;
    int cur = target;
    while (cur >= 0 && len < kCells) {
        outPath[len++] = cur;
        cur = parent[cur];
    }
    for (int i = 0; i < len / 2; ++i) {
        int tmp = outPath[i];
        outPath[i] = outPath[len - 1 - i];
        outPath[len - 1 - i] = tmp;
    }
    return len;
}

uint8_t dirBetween(int a, int b) {
    for (uint8_t d = 0; d < 4; ++d) {
        if (neighborCell(a, d) == b) {
            return d;
        }
    }
    return DIR_N;
}

void queueActionsForPath(const int path[kCells], int pathLen) {
    gActCount = 0;
    gActIdx   = 0;
    uint8_t h = gHeading;
    for (int i = 0; i < pathLen - 1 && gActCount + 2 < kMaxActions; ++i) {
        uint8_t d = dirBetween(path[i], path[i + 1]);
        uint8_t turn = static_cast<uint8_t>((d - h + 4U) & 3U);
        if (turn == 1U)      gActions[gActCount++] = 'R';
        else if (turn == 2U) gActions[gActCount++] = 'B';
        else if (turn == 3U) gActions[gActCount++] = 'L';
        gActions[gActCount++] = 'F';
        h = d;
    }
}

void computeAndSaveClues();

// Returns: 0 = explore/goto actions queued, 1 = arrived at end cell, -1 = no end found
int planNext() {
    int dist[kCells], parent[kCells];
    bfsFrom(gPos, dist, parent, true);

    // Pick best reachable unvisited frontier cell (matches maze_map.py score)
    int bestCell = -1;
    float bestScore = 1e9f;
    for (int i = 0; i < kCells; ++i) {
        if (dist[i] >= 0 && !gVisited[i]) {
            float sc = static_cast<float>(dist[i]);
            if (gEndCell >= 0) {
                int mh = abs(cellCol(i) - cellCol(gEndCell)) + abs(cellRow(i) - cellRow(gEndCell));
                // Subtract so far branches are cleared FIRST and exploration finishes right next to gEndCell!
                sc -= cfg::S2_END_WEIGHT * static_cast<float>(mh);
            }
            if (sc < bestScore) {
                bestScore = sc;
                bestCell  = i;
            }
        }
    }

    int path[kCells];
    if (bestCell >= 0) {
        int len = buildPath(parent, bestCell, path);
        queueActionsForPath(path, len);
        Console.printf("[S2] EXPLORE (%d,%d) -> (%d,%d) [%d actions]\r\n",
                      cellCol(gPos), cellRow(gPos),
                      cellCol(bestCell), cellRow(bestCell), gActCount);
        return 0;
    }

    // Whole reachable maze explored! Head to endCell (if RED/exit door not found, pick farthest visited cell != (0,0))
    if (gEndCell < 0 || gEndCell == cellIdx(0, 0) || dist[gEndCell] < 0) {
        int fallback = -1;
        int bestRank = -1;
        for (int i = 0; i < kCells; ++i) {
            if (i != cellIdx(0, 0) && gVisited[i] && dist[i] >= 0) {
                int rank = cellRow(i) * 16 + cellCol(i);
                if (rank > bestRank) {
                    bestRank = rank;
                    fallback = i;
                }
            }
        }
        if (fallback < 0) {
            fallback = cellIdx(0, 0);
        }
        Console.printf("[S2] WARN: NO RED tile or North exit door detected; fallback EndCell=(%d,%d)\r\n",
                       cellCol(fallback), cellRow(fallback));
        gEndCell = fallback;
    }

    if (gPos == gEndCell) {
        return 1;  // Arrived!
    }

    if (dist[gEndCell] >= 0) {
        // Whole maze is now 100% explored -> compute, print, and save clues to NVS IMMEDIATELY!
        if (!gCluesReady) {
            computeAndSaveClues();
            printMap();
        }
        int len = buildPath(parent, gEndCell, path);
        queueActionsForPath(path, len);
        Console.printf("[S2] GOTO_END (%d,%d) -> (%d,%d) [%d actions]\r\n",
                      cellCol(gPos), cellRow(gPos),
                      cellCol(gEndCell), cellRow(gEndCell), gActCount);
        return 0;
    }
    return -1;
}

void computeAndSaveClues() {
    uint8_t blues = 0, greens = 0, reds = 0;
    for (int i = 0; i < kCells; ++i) {
        if (gTile[i] == Tile::BLUE)  ++blues;
        if (gTile[i] == Tile::GREEN) ++greens;
        if (gTile[i] == Tile::RED)   ++reds;
    }

    int dist[kCells], parent[kCells];
    bfsFrom(cellIdx(0, 0), dist, parent, false);

    uint8_t rTurns = 0, lTurns = 0;
    gShortLen = 0;
    if (gEndCell >= 0 && dist[gEndCell] >= 0) {
        gShortLen = buildPath(parent, gEndCell, gShortPath);
        uint8_t h = DIR_N;  // Robot enters (0,0) heading NORTH
        for (int i = 0; i < gShortLen - 1; ++i) {
            uint8_t d = dirBetween(gShortPath[i], gShortPath[i + 1]);
            uint8_t turn = static_cast<uint8_t>((d - h + 4U) & 3U);
            if (turn == 1U)      ++rTurns;
            else if (turn == 3U) ++lTurns;
            h = d;
        }
        // Any turn made inside gEndCell to align with exit door is NOT counted (Rulebook p.11)
    }

    gClueB = blues;
    gClueG = greens;
    gClueR = rTurns;
    gClueL = lTurns;
    gCluesReady = true;

    cal::saveClues(gClueB, gClueG, gClueR, gClueL);

    Console.printf("\r\n================ [S2] MAZE SOLVED ================\r\n");
    Console.printf("  Blue tiles  (Cyl 1 pos):  %u", gClueB);
    for (int i = 0; i < kCells; ++i) {
        if (gTile[i] == Tile::BLUE) Console.printf(" (%d,%d)", cellCol(i), cellRow(i));
    }
    Console.printf("\r\n");

    Console.printf("  Green tiles (Cube 1 pos): %u", gClueG);
    for (int i = 0; i < kCells; ++i) {
        if (gTile[i] == Tile::GREEN) Console.printf(" (%d,%d)", cellCol(i), cellRow(i));
    }
    Console.printf("\r\n");

    Console.printf("  Red tiles   (Exit mark):  %u", reds);
    for (int i = 0; i < kCells; ++i) {
        if (gTile[i] == Tile::RED) Console.printf(" (%d,%d)", cellCol(i), cellRow(i));
    }
    Console.printf(" | EndCell=(%d,%d)\r\n", cellCol(gEndCell), cellRow(gEndCell));

    Console.printf("  Right turns (Cyl 2 pos):  %u\r\n", gClueR);
    Console.printf("  Left turns  (Cube 2 pos): %u\r\n", gClueL);

    Console.printf("  Shortest path (%d cells, enter (0,0) heading N):\r\n    ", gShortLen);
    uint8_t h = DIR_N;
    for (int i = 0; i < gShortLen; ++i) {
        int cell = gShortPath[i];
        Console.printf("(%d,%d)", cellCol(cell), cellRow(cell));
        if (i < gShortLen - 1) {
            uint8_t d = dirBetween(gShortPath[i], gShortPath[i + 1]);
            uint8_t turn = static_cast<uint8_t>((d - h + 4U) & 3U);
            if (turn == 1U)      Console.printf("[R]");
            else if (turn == 3U) Console.printf("[L]");
            else if (turn == 2U) Console.printf("[B]");
            Console.printf("->");
            h = d;
        } else {
            Console.printf("[EXIT]");
        }
    }
    Console.printf("\r\n==================================================\r\n");

    cal::printSection3Plan(cal::clues());
}

void stopDriveImmediate() {
    hal::drive::stop();
    gTgtL = gTgtR = 0.0f;
    gAppL = gAppR = 0.0f;
}

void resetStallWatch(uint32_t now) {
    gStallRefMm = odomMm();
    gStallRefMs = now;
    gStallBoost = 0.0f;
}

void updateStallWatch(uint32_t now) {
    if (now - gStallRefMs < 300UL) {
        return;
    }
    float curMm = odomMm();
    if (fabsf(curMm - gStallRefMm) < 3.0f) {
        gStallBoost = clampf(gStallBoost + 14.0f, 0.0f, 32.0f);
    } else {
        gStallBoost = 0.0f;
    }
    gStallRefMm = curMm;
    gStallRefMs = now;
}

void updateCorridorModel(int16_t l, int16_t r) {
    // Only learn from clean, symmetric two-wall corridors (rejects transient corner spikes like R=102)
    if (l >= 18 && l < 115 && r >= 18 && r < 115) {
        int16_t sum = static_cast<int16_t>(l + r);
        if (sum >= 85 && sum <= 145) {
            float halfGap = 0.5f * static_cast<float>(sum);
            if (!gCorridorLearned) {
                gSideTargetMm    = halfGap;
                gCorridorLearned = true;
                Console.printf("[S2] Learned corridor half-gap=%.1f mm (L=%d R=%d)\r\n",
                               gSideTargetMm, l, r);
            } else {
                gSideTargetMm = 0.85f * gSideTargetMm + 0.15f * halfGap;
            }
        }
    }
}

float measureLateralOffsetMm() {
    int16_t l = gTof[3].value;
    int16_t r = gTof[4].value;
    bool lWall = (l < cfg::S2_WALL_THRESH_SIDE_MM);
    bool rWall = (r < cfg::S2_WALL_THRESH_SIDE_MM);
    if (lWall && rWall) {
        return static_cast<float>(r - l) * 0.5f;  // +ve = displaced left (closer to left wall)
    }
    if (gCorridorLearned && lWall) {
        return gSideTargetMm - static_cast<float>(l);
    }
    if (gCorridorLearned && rWall) {
        return static_cast<float>(r) - gSideTargetMm;
    }
    return 0.0f;
}

void resetTurnController(float forcedDir = 0.0f) {
    gTurnErrInt     = 0.0f;
    gTurnPrevErr    = 0.0f;
    gUturnForcedDir = forcedDir;
    gSettleCount    = 0;
}

void resetWallYawTrack() {
    gWallYawInitL  = false;
    gWallYawValidL = false;
    gWallYawInitR  = false;
    gWallYawValidR = false;
}

void updateWallYawTrack(float travelled, float yawDeg) {
    if (travelled < 45.0f) {
        return;
    }
    int16_t l = gTof[3].value;
    int16_t r = gTof[4].value;

    if (!gWallYawInitL) {
        gWallYawInitL = true;
        if (l >= 20 && l <= 115) {
            gWallYawValidL = true;
            gWallYawS0L    = travelled;
            gWallYawDist0L = static_cast<float>(l);
            gWallYawH0L    = yawDeg;
        }
    } else if (gWallYawValidL) {
        if (l < 15 || l > 125 || fabsf(wrap180(yawDeg - gWallYawH0L)) > 7.0f) {
            gWallYawValidL = false;
        }
    }

    if (!gWallYawInitR) {
        gWallYawInitR = true;
        if (r >= 20 && r <= 115) {
            gWallYawValidR = true;
            gWallYawS0R    = travelled;
            gWallYawDist0R = static_cast<float>(r);
            gWallYawH0R    = yawDeg;
        }
    } else if (gWallYawValidR) {
        if (r < 15 || r > 125 || fabsf(wrap180(yawDeg - gWallYawH0R)) > 7.0f) {
            gWallYawValidR = false;
        }
    }
}

void applyWallYawCorrection(float travelled, float yawDeg) {
    auto applyOne = [&](bool valid, float s0, float d0, float h0, int16_t dNow, bool isLeft) -> bool {
        if (!valid) return false;
        float dS = travelled - s0;
        if (dS < 110.0f) return false;
        float dd = static_cast<float>(dNow) - d0;
        if (fabsf(dd) > 45.0f) return false;
        // Left wall getting closer (dd < 0) => robot angled +CCW relative to wall
        // Right wall getting closer (dd < 0) => robot angled -CW relative to wall
        float thetaRelWall = atan2f(isLeft ? -dd : dd, dS) * 57.29578f;
        float avgYaw       = wrap180(h0 + 0.5f * wrap180(yawDeg - h0));
        float wallWorldYaw = wrap180(avgYaw - thetaRelWall);
        float newRef       = wrap180(wallWorldYaw + static_cast<float>(gHeading) * 90.0f);
        float delta        = wrap180(newRef - gRefYawDeg);
        if (fabsf(delta) <= 8.0f) {
            gRefYawDeg = wrap180(gRefYawDeg + 0.30f * delta);
            Console.printf("[S2] WALL-YAW (%c) dd=%+.0f/dS=%.0f -> ref=%+.1f (d=%+.1f)\r\n",
                           isLeft ? 'L' : 'R', dd, dS, gRefYawDeg, delta);
            return true;
        }
        return false;
    };

    if (!applyOne(gWallYawValidL, gWallYawS0L, gWallYawDist0L, gWallYawH0L, gTof[3].value, true)) {
        (void)applyOne(gWallYawValidR, gWallYawS0R, gWallYawDist0R, gWallYawH0R, gTof[4].value, false);
    }
}

void observeCurrentCell() {
    int16_t f0 = gTof[0].value;
    int16_t l  = gTof[3].value;
    int16_t r  = gTof[4].value;

    updateCorridorModel(l, r);

    bool frontWall = (f0 < cfg::S2_WALL_THRESH_MM);
    bool leftWall  = (l  < cfg::S2_WALL_THRESH_SIDE_MM);
    bool rightWall = (r  < cfg::S2_WALL_THRESH_SIDE_MM);

    uint8_t dF = gHeading;
    uint8_t dL = static_cast<uint8_t>((gHeading + 3U) & 3U);
    uint8_t dR = static_cast<uint8_t>((gHeading + 1U) & 3U);
    uint8_t dB = static_cast<uint8_t>((gHeading + 2U) & 3U);

    bool alreadyVisited = gVisited[gPos];

    // Record internal walls: on revisit protect side openings from grazed posts (> 95 mm),
    // but ALWAYS trust a solid close wall (< 100 mm) so we never loop on a real wall!
    auto recordDir = [&](uint8_t d, bool isWall, int16_t distMm) {
        if (neighborCell(gPos, d) >= 0) {
            if (alreadyVisited && gWall[gPos][d] == 0 && isWall && distMm > 100) {
                return;  // Protect open passage from marginal/grazed-post revisit reading
            }
            setWall(gPos, d, isWall);
        } else if (d == DIR_N && gPos != cellIdx(0, 0) && distMm > cfg::S2_EXIT_DOOR_OPEN_MM) {
            gExitDoorDir = static_cast<int8_t>(d);
            if (gEndCell < 0) {
                gEndCell = gPos;
                Console.printf("[S2] EXIT DOOR detected NORTH at (%d,%d) (dist=%d mm)\r\n",
                               cellCol(gPos), cellRow(gPos), distMm);
            }
        }
    };

    recordDir(dF, frontWall, f0);
    recordDir(dL, leftWall,  l);
    recordDir(dR, rightWall, r);
    // The edge we just entered from (behind us) is guaranteed open inside the maze
    if (gPos != cellIdx(0, 0) && neighborCell(gPos, dB) >= 0) {
        setWall(gPos, dB, false);
    }

    gVisited[gPos] = true;

    // Combine current center color read with latched approach color
    Tile centerTile = readFloorTileNow();
    Tile detected = (centerTile != Tile::NONE) ? centerTile : gApproachTile;

    if (detected == Tile::BLUE || detected == Tile::GREEN) {
        gTile[gPos] = detected;
    } else if (detected == Tile::RED && gPos != cellIdx(0, 0)) {
        gTile[gPos] = Tile::RED;
        gEndCell    = gPos;
        Console.printf("[S2] RED END CELL detected at (%d,%d)!\r\n", cellCol(gPos), cellRow(gPos));
    }

    const char* tStr = (detected == Tile::BLUE)  ? "BLUE" :
                       (detected == Tile::GREEN) ? "GREEN" :
                       (detected == Tile::RED)   ? "RED" : "none";
    Console.printf("[S2] OBS (%d,%d) h=%u | W(F=%d L=%d R=%d) mm(%d,%d,%d) | tile=%s\r\n",
                  cellCol(gPos), cellRow(gPos), gHeading,
                  frontWall ? 1 : 0, leftWall ? 1 : 0, rightWall ? 1 : 0,
                  f0, l, r, tStr);
}

void beginAction(char act, uint32_t now) {
    gStateT0     = now;
    gSettleCount = 0;

    if (act == 'L' || act == 'R' || act == 'B') {
        // Pre-turn corner-clearance guard: if too close to a front wall (< 46 mm), back up to 52 mm BEFORE turning!
        int16_t fSafe = frontSafeMm();
        if (!gTurnBackedOff && fSafe < static_cast<int16_t>(cfg::S2_TURN_MIN_FRONT_MM)) {
            gTurnBackedOff   = true;
            if (gActIdx > 0) --gActIdx;  // Re-dispatch this exact turn once backed off
            gAlignTargetF0Mm = cfg::S2_TURN_CLEAR_FRONT_MM;
            gAlignErrInt     = 0.0f;
            gSettleCount     = 0;
            gStateT0         = now;
            gState           = St::ALIGN_FRONT;
            Console.printf("[S2] PRE-TURN CLEARANCE (%c): F0=%d < %.0f mm -> backing to %.0f mm\r\n",
                           act, fSafe, cfg::S2_TURN_MIN_FRONT_MM, gAlignTargetF0Mm);
            return;
        }
        gTurnBackedOff = false;

        // Layer 1: Convert pre-turn lateral/front wall offset into longitudinal bias for next cell
        if (act == 'L' || act == 'R') {
            float latMm = clampf(measureLateralOffsetMm(), -45.0f, 45.0f);
            // If shifted LEFT (+latMm) and turning LEFT, we are already closer to the next cell
            gNextCellBiasMm = (act == 'L') ? -latMm : latMm;
            if (fabsf(gNextCellBiasMm) >= 8.0f) {
                Console.printf("[S2] PRE-TURN BIAS (%c): lat=%+.0f mm -> nextCell=%.0f mm\r\n",
                               act, latMm, cfg::S2_CELL_SIZE_MM + gNextCellBiasMm);
            }
        } else {
            // 180 deg turn: compensate offset from exact geometric cell center (39 mm)
            if (fSafe < 150) {
                gNextCellBiasMm = clampf(cfg::S2_FRONT_CENTER_MM - static_cast<float>(fSafe), -45.0f, 45.0f);
            } else {
                gNextCellBiasMm = 0.0f;
            }
        }

        float forcedDir = 0.0f;
        if (act == 'R') {
            gHeading = static_cast<uint8_t>((gHeading + 1U) & 3U);
        } else if (act == 'B') {
            gHeading = static_cast<uint8_t>((gHeading + 2U) & 3U);
            // U-turn toward whichever side (L vs R) has MORE wall clearance!
            int16_t lMm = gTof[3].value;
            int16_t rMm = gTof[4].value;
            forcedDir = (lMm > rMm) ? 1.0f : -1.0f;  // +1 = CCW (left), -1 = CW (right)
            Console.printf("[S2] U-TURN via %s (L=%d R=%d mm)\r\n",
                           (forcedDir > 0.0f) ? "LEFT" : "RIGHT", lMm, rMm);
        } else {
            gHeading = static_cast<uint8_t>((gHeading + 3U) & 3U);
        }
        gTargetYawDeg = headingTargetYaw(gHeading);
        resetTurnController(forcedDir);
        gState        = St::TURN;
    } else {
        // 'F': drive forward one cell (250 mm + pre-turn wall alignment bias)
        gTurnBackedOff  = false;
        gDriveStartMm   = odomMm();
        gDriveTargetMm = clampf(cfg::S2_CELL_SIZE_MM + gNextCellBiasMm, 190.0f, 310.0f);
        gNextCellBiasMm = 0.0f;
        gTargetYawDeg  = headingTargetYaw(gHeading);

        // Layer 2: Snapshot side wall states for mid-cell wall-edge longitudinal reset
        int16_t l = gTof[3].value;
        int16_t r = gTof[4].value;
        gEdgeInitL   = (l < cfg::S2_EDGE_WALL_MM) ? 1 : (l > cfg::S2_EDGE_OPEN_MM ? 0 : -1);
        gEdgeInitR   = (r < cfg::S2_EDGE_WALL_MM) ? 1 : (r > cfg::S2_EDGE_OPEN_MM ? 0 : -1);
        gEdgeDebL    = 0;
        gEdgeDebR    = 0;
        gEdgeSnapped = false;
        resetWallYawTrack();

        resetStallWatch(now);
        gUnhookCount   = 0;
        gApproachTile  = Tile::NONE;
        gApproachHits  = 0;
        gLastRawTile   = Tile::NONE;
        gState         = St::DRIVE_CELL;
    }
}

void dispatchNextOrObserve(uint32_t now) {
    if (gActIdx < gActCount) {
        char act = gActions[gActIdx++];
        // Safety guard: if about to drive forward but front wall unexpectedly blocks us, mark it & re-plan!
        if (act == 'F' && frontSafeMm() < cfg::S2_WALL_THRESH_MM) {
            Console.printf("[S2] WARN: unexpected front wall (%d mm) at (%d,%d), marking wall & re-planning\r\n",
                          frontSafeMm(), cellCol(gPos), cellRow(gPos));
            if (neighborCell(gPos, gHeading) >= 0) {
                setWall(gPos, gHeading, true);
            }
            gActCount = gActIdx = 0;
            gState    = St::OBSERVE;
            gStateT0  = now;
            return;
        }
        beginAction(act, now);
    } else {
        gState   = St::OBSERVE;
        gStateT0 = now;
    }
}

bool canSquareToFrontWall() {
    if (!cfg::S2_SQUARE_ENABLE) return false;
    int16_t f0 = gTof[0].value;
    int16_t fl = gTof[1].value;
    int16_t fr = gTof[2].value;
    int16_t l  = gTof[3].value;
    int16_t r  = gTof[4].value;
    // Guarantee both FL and FR beams hit the flat front wall (closer than side walls, not shooting past openings)
    bool hitsFront = (f0 < 120) && (f0 < l + 10) && (f0 < r + 10) &&
                     (fl < 190) && (fr < 190) &&
                     (abs(fl - fr) < cfg::S2_SQUARE_MAX_DIFF_MM);
    return hitsFront;
}

void enterSquareOrNext(float yawDeg, uint32_t now) {
    if (canSquareToFrontWall()) {
        int16_t diffMm = static_cast<int16_t>(gTof[2].value - gTof[1].value);
        if (abs(diffMm) <= cfg::S2_SQUARE_TOL_MM) {
            // Already square to front wall -> silently zero small gyro drift!
            float newRef = wrap180(yawDeg + static_cast<float>(gHeading) * 90.0f);
            float delta  = wrap180(newRef - gRefYawDeg);
            if (fabsf(delta) <= cfg::S2_SQUARE_MAX_DEG) {
                gRefYawDeg = wrap180(gRefYawDeg + 0.5f * delta);
            }
            dispatchNextOrObserve(now);
            return;
        }
        gSquareStartYaw  = yawDeg;
        gAlignPulsing    = false;
        gAlignSubT0      = now;
        gAlignPulseDurMs = 0;
        gAlignDir        = 0.0f;
        gAlignPulses     = 0;
        gStateT0         = now;
        gState           = St::SQUARE;
        Console.printf("[S2] SQUARE start (F0=%d FL=%d FR=%d diff=%d)\r\n",
                       gTof[0].value, gTof[1].value, gTof[2].value, diffMm);
    } else {
        dispatchNextOrObserve(now);
    }
}

void trySideEdgeSnap(float travelled) {
    if (!cfg::S2_EDGE_ALIGN_ENABLE || gEdgeSnapped || travelled < 65.0f || travelled > 185.0f) {
        return;
    }

    auto checkSide = [&](int16_t mm, int8_t initSt, uint8_t& deb, char sideCh) -> bool {
        if (initSt < 0) return false;
        if (initSt == 0) {
            // Started OPEN -> watch for side wall appearing at cone-calibrated ~92 mm
            if (mm < cfg::S2_EDGE_WALL_MM) {
                if (++deb >= 2U) {
                    float newTgt = travelled + (cfg::S2_CELL_SIZE_MM - cfg::S2_EDGE_OPEN_TO_WALL_MM);
                    float corr   = newTgt - gDriveTargetMm;
                    if (fabsf(corr) <= cfg::S2_EDGE_MAX_CORR_MM) {
                        Console.printf("[S2] EDGE-ALIGN %c (open->wall) trav=%.0f -> tgt=%.0f (was %.0f)\r\n",
                                       sideCh, travelled, newTgt, gDriveTargetMm);
                        gDriveTargetMm = newTgt;
                        gEdgeSnapped   = true;
                        return true;
                    }
                }
            } else {
                deb = 0;
            }
        } else {
            // Started WALL -> watch for side wall ending at cone-calibrated ~142 mm
            if (mm > cfg::S2_EDGE_OPEN_MM) {
                if (++deb >= 2U) {
                    float newTgt = travelled + (cfg::S2_CELL_SIZE_MM - cfg::S2_EDGE_WALL_TO_OPEN_MM);
                    float corr   = newTgt - gDriveTargetMm;
                    if (fabsf(corr) <= cfg::S2_EDGE_MAX_CORR_MM) {
                        Console.printf("[S2] EDGE-ALIGN %c (wall->open) trav=%.0f -> tgt=%.0f (was %.0f)\r\n",
                                       sideCh, travelled, newTgt, gDriveTargetMm);
                        gDriveTargetMm = newTgt;
                        gEdgeSnapped   = true;
                        return true;
                    }
                }
            } else {
                deb = 0;
            }
        }
        return false;
    };

    if (!checkSide(gTof[3].value, gEdgeInitL, gEdgeDebL, 'L')) {
        (void)checkSide(gTof[4].value, gEdgeInitR, gEdgeDebR, 'R');
    }
}

void printStatusLog(float yawDeg) {
    Console.printf("S2 %-10s | C(%d,%d) h=%u | F0 %4d FL %4d FR %4d L %4d R %4d | YAW %+6.1f TGT %+6.1f | PWM %+4d/%+4d T%+3.0f\r\n",
                  stateName(),
                  cellCol(gPos), cellRow(gPos), gHeading,
                  gTof[0].value, gTof[1].value, gTof[2].value, gTof[3].value, gTof[4].value,
                  yawDeg, gTargetYawDeg,
                  static_cast<int>(lroundf(gAppL)), static_cast<int>(lroundf(gAppR)),
                  gDriveTrimPwm);
}

void driveStraightWithWalls(float remainingMm, float yawDeg, float dt) {
    // Proportional speed taper over the final 115 mm so robot approaches walls slowly & never hits them
    float frac = clampf(remainingMm / 115.0f, 0.0f, 1.0f);
    float base = cfg::S2_APPROACH_PWM + frac * (cfg::S2_DRIVE_PWM - cfg::S2_APPROACH_PWM) + gStallBoost;

    // Auto-learn true corridor half-gap whenever both walls are visible
    int16_t l = gTof[3].value;
    int16_t r = gTof[4].value;
    updateCorridorModel(l, r);

    // For centering, ignore marginal 105..145 mm readings (those are wall edges ending into an opening!)
    bool lWall = (l < 105);
    bool rWall = (r < 105);
    float latMm = 0.0f;  // +ve = displaced left (too close to left wall)
    if (lWall && rWall) {
        latMm = static_cast<float>(r - l) * 0.5f;
    } else if (gCorridorLearned && lWall) {
        latMm = gSideTargetMm - static_cast<float>(l);
    } else if (gCorridorLearned && rWall) {
        latMm = static_cast<float>(r) - gSideTargetMm;
    } else {
        // Before corridor width is learned, hold straight gyro unless dangerously close (< 45 mm)
        if (lWall && l < 45) latMm = static_cast<float>(45 - l);
        if (rWall && r < 45) latMm = static_cast<float>(r - 45);
    }

    // Extra keepout push whenever either side wall is tighter than 45 mm so turns never clip a wall
    if (lWall && l < 45) latMm += 0.8f * static_cast<float>(45 - l);
    if (rWall && r < 45) latMm -= 0.8f * static_cast<float>(45 - r);

    // Displaced left (+latMm) -> steer right (-heading offset)
    float headOffset = clampf(-cfg::S2_KP_LATERAL * latMm,
                              -cfg::S2_MAX_LAT_OFFSET_DEG,
                               cfg::S2_MAX_LAT_OFFSET_DEG);

    // Diagonal FL+45 / FR-45 corner-post guard: actively dodge upcoming wall corners before clipping!
    int16_t f0 = frontSafeMm();
    int16_t fl = gTof[1].value;
    int16_t fr = gTof[2].value;
    bool cornerDodging = false;
    if (f0 > 115) {
        if (fl < cfg::S2_CORNER_GUARD_MM && fr > fl + 20) {
            headOffset -= clampf(0.45f * static_cast<float>(cfg::S2_CORNER_GUARD_MM - fl), 0.0f, 15.0f);
            cornerDodging = true;
        } else if (fr < cfg::S2_CORNER_GUARD_MM && fl > fr + 20) {
            headOffset += clampf(0.45f * static_cast<float>(cfg::S2_CORNER_GUARD_MM - fr), 0.0f, 15.0f);
            cornerDodging = true;
        }
        headOffset = clampf(headOffset, -18.0f, 18.0f);
    }

    // PID heading controller: adaptive I-trim cancels L/R motor mismatch (only learns on steady centered driving)
    float errDeg = wrap180((gTargetYawDeg + headOffset) - yawDeg);
    if (!cornerDodging && gStallBoost == 0.0f && fabsf(latMm) < 12.0f && fabsf(errDeg) < 12.0f) {
        gDriveTrimPwm = clampf(gDriveTrimPwm + cfg::S2_KI_HEADING * errDeg * dt, -14.0f, 14.0f);
    }
    float steer = clampf(cfg::S2_KP_HEADING * errDeg - cfg::S2_KD_HEADING * gYawRateDps + gDriveTrimPwm,
                         -cfg::S2_STEER_MAX_PWM, cfg::S2_STEER_MAX_PWM);

    // Positive steer turns left (slows L, speeds R); lift both wheels so inner wheel NEVER stalls on rigifoam
    float lCmd = base - steer;
    float rCmd = base + steer;
    float minCmd = (lCmd < rCmd) ? lCmd : rCmd;
    if (minCmd < cfg::S2_MIN_MOVE_PWM) {
        float lift = cfg::S2_MIN_MOVE_PWM - minCmd;
        lCmd += lift;
        rCmd += lift;
    }
    gTgtL = clampf(lCmd, cfg::S2_MIN_MOVE_PWM, 230.0f);
    gTgtR = clampf(rCmd, cfg::S2_MIN_MOVE_PWM, 230.0f);
}

// Continuous PID turn controller: P pulls to target, D damps angular velocity to prevent overshoot,
// I gently ramps over rigifoam static friction to balance tiny residual errors cleanly to +/-2.2 deg!
void driveTurnPid(float targetYawDeg, float yawDeg, float dt, bool& done) {
    float err = wrap180(targetYawDeg - yawDeg);
    if (gUturnForcedDir != 0.0f) {
        if (fabsf(err) > 120.0f) {
            // Keep U-turn rotating toward the side with higher wall clearance past the +/-180 cut
            err = gUturnForcedDir * fabsf(err);
        } else {
            gUturnForcedDir = 0.0f;
        }
    }
    done = false;

    // Settle inside tolerance when rotational momentum is damped out
    if (fabsf(err) <= cfg::S2_TURN_TOL_DEG && fabsf(gYawRateDps) < 25.0f) {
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

    // Reset integral on zero-crossing so stored I never pushes overshoot!
    if (err * gTurnPrevErr < 0.0f) {
        gTurnErrInt = 0.0f;
    }
    gTurnPrevErr = err;

    // Integrate only inside +/-20 deg (breaks rigifoam stiction gently for fine balancing)
    if (fabsf(err) < 20.0f) {
        gTurnErrInt = clampf(gTurnErrInt + err * dt, -8.0f, 8.0f);
    } else {
        gTurnErrInt = 0.0f;
    }

    float pid = cfg::S2_TURN_KP * err + cfg::S2_TURN_KI * gTurnErrInt - cfg::S2_TURN_KD * gYawRateDps;

    // If D damping cancels P while approaching target, brake cleanly and let it settle
    if (fabsf(pid) < 3.5f) {
        stopDriveImmediate();
        return;
    }

    float dir = (pid > 0.0f) ? 1.0f : -1.0f;  // +1 = CCW (left): L negative, R positive
    float pwm = clampf(cfg::S2_TURN_BASE_PWM + fabsf(pid) * 0.45f,
                       cfg::S2_TURN_BASE_PWM, cfg::S2_TURN_MAX_PWM);
    gTgtL = -dir * pwm;
    gTgtR =  dir * pwm;
}

bool isDriveState(St s) {
    return s == St::ENTER_CELL || s == St::TURN || s == St::DRIVE_CELL || s == St::UNHOOK ||
           s == St::ALIGN_FRONT || s == St::SQUARE || s == St::EXIT_TURN || s == St::EXIT_DRIVE;
}

bool isDirectControlMode() {
    // PID turns, PID front-align, SQUARE pulses, and UNHOOK respond immediately without slow ramp lag
    return gState == St::TURN || gState == St::EXIT_TURN ||
           gState == St::ALIGN_FRONT || gState == St::UNHOOK ||
           (gState == St::SQUARE && gAlignPulsing);
}

}  // namespace

void begin() {
    resetMazeGraph();
    for (uint8_t i = 0; i < TOF_COUNT; ++i) {
        gTof[i].reset();
        gRawTof[i] = cfg::S1_TOF_MAX_MM;
    }
    gState     = St::IDLE;
    gCompleted = false;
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

const char* stateName() {
    switch (gState) {
        case St::IDLE:       return "IDLE";
        case St::CALIB:      return "CALIB";
        case St::ARMED:      return "ARMED";
        case St::ENTER_CELL: return "ENTER_CELL";
        case St::OBSERVE:    return "OBSERVE";
        case St::TURN:        return "TURN";
        case St::POST_TURN:   return "POST_TURN";
        case St::DRIVE_CELL:  return "DRIVE_CELL";
        case St::UNHOOK:      return "UNHOOK";
        case St::ALIGN_FRONT: return "ALIGN_F0";
        case St::SQUARE:      return "SQUARE";
        case St::EXIT_TURN:  return "EXIT_TURN";
        case St::EXIT_DRIVE: return "EXIT_DRIVE";
        default:             return "?";
    }
}

void requestStartStandalone() {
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
        Console.printf("[S2] REFUSED: IMU/F0 missing\r\n");
        hal::ui::setRgb(50, 0, 0);
        return;
    }

    resetMazeGraph();
    for (uint8_t i = 0; i < TOF_COUNT; ++i) {
        gTof[i].reset();
        gRawTof[i] = cfg::S1_TOF_MAX_MM;
    }
    gCompleted = false;
    gTgtL = gTgtR = gAppL = gAppR = 0.0f;

    uint32_t now = millis();
    gCalSumZ    = 0;
    gCalCount   = 0;
    gStateT0    = now;
    gLastTickMs = now;
    gLastLogMs  = now;
    gState      = St::CALIB;
    hal::ui::setRgb(50, 40, 0);  // Yellow = calibrating
    Console.printf("[S2] START (standalone at cell (0,0) facing NORTH): hold still, zeroing gyro...\r\n");
}

void startFromTransition() {
    if (gState != St::IDLE) {
        return;
    }
    resetMazeGraph();
    for (uint8_t i = 0; i < TOF_COUNT; ++i) {
        gTof[i].reset();
        gRawTof[i] = cfg::S1_TOF_MAX_MM;
    }
    gCompleted = false;
    gTgtL = gTgtR = gAppL = gAppR = 0.0f;

    // Robot arrives from S1 GATE facing NORTH on the RED transition corridor
    gRefYawDeg     = hal::sensors::imu::yawDeg();
    gPrevYawDeg    = gRefYawDeg;
    gYawRateDps    = 0.0f;
    gTargetYawDeg  = gRefYawDeg;
    gDriveStartMm  = odomMm();
    gDriveTargetMm = cfg::S2_CELL_SIZE_MM * 0.5f;  // Advance 125 mm into center of cell (0,0)

    uint32_t now = millis();
    resetStallWatch(now);
    gRunT0      = now;
    gStateT0    = now;
    gLastTickMs = now;
    gLastLogMs  = now;
    gState      = St::ENTER_CELL;
    hal::ui::setRgb(0, 50, 0);
    Console.printf("[S2] HANDOFF from S1: advancing %.0f mm into maze cell (0,0)...\r\n", gDriveTargetMm);
}

void requestStop(const char* why) {
    hal::drive::stop();
    gTgtL = gTgtR = gAppL = gAppR = 0.0f;
    hal::ui::setRgb(50, 0, 0);  // Red = stopped
    Console.printf("[S2] STOP (%s) -> IDLE at cell (%d,%d)\r\n",
                  (why != nullptr) ? why : "stop", cellCol(gPos), cellRow(gPos));
    gState = St::IDLE;
}

void printMap() {
    bool onShort[kCells] = {};
    for (int i = 0; i < gShortLen; ++i) {
        if (gShortPath[i] >= 0 && gShortPath[i] < kCells) {
            onShort[gShortPath[i]] = true;
        }
    }

    Console.printf("\r\n=== Section 2 Explored Maze (9x4; S=start E=end B=blue G=green *=shortest) ===\r\n");
    for (int r = kRows - 1; r >= 0; --r) {
        // Top border of row r
        for (int c = 0; c < kCols; ++c) {
            int idx = cellIdx(c, r);
            Console.printf("+%s", (gWall[idx][DIR_N] == 1) ? "---" : (gWall[idx][DIR_N] == 0 ? "   " : " ? "));
        }
        Console.printf("+\r\n");

        // Cell interiors & vertical walls
        for (int c = 0; c < kCols; ++c) {
            int idx = cellIdx(c, r);
            char leftCh = (gWall[idx][DIR_W] == 1) ? '|' : (gWall[idx][DIR_W] == 0 ? ' ' : '?');
            char mid = gVisited[idx] ? '.' : ' ';
            if (onShort[idx])                mid = '*';
            if (gTile[idx] == Tile::BLUE)    mid = 'B';
            if (gTile[idx] == Tile::GREEN)   mid = 'G';
            if (idx == cellIdx(0, 0))        mid = 'S';
            if (idx == gEndCell)             mid = 'E';
            Console.printf("%c %c ", leftCh, mid);
        }
        int lastIdx = cellIdx(kCols - 1, r);
        Console.printf("%c\r\n", (gWall[lastIdx][DIR_E] == 1) ? '|' : ' ');
    }
    // Bottom border of row 0
    for (int c = 0; c < kCols; ++c) {
        int idx = cellIdx(c, 0);
        Console.printf("+%s", (gWall[idx][DIR_S] == 1) ? "---" : "   ");
    }
    Console.printf("+\r\n");

    if (gCluesReady) {
        Console.printf("Clues: B=%u (Cyl1)  G=%u (Cube1)  R=%u (Cyl2)  L=%u (Cube2) | Shortest=%d cells\r\n",
                      gClueB, gClueG, gClueR, gClueL, gShortLen);
        cal::printSection3Plan(cal::clues());
    } else {
        uint8_t b = 0, g = 0, r = 0, vis = 0;
        for (int i = 0; i < kCells; ++i) {
            if (gVisited[i]) ++vis;
            if (gTile[i] == Tile::BLUE)  ++b;
            if (gTile[i] == Tile::GREEN) ++g;
            if (gTile[i] == Tile::RED)   ++r;
        }
        Console.printf("In progress: visited=%u/36 | Blue=%u Green=%u Red=%u | robot=(%d,%d) h=%u\r\n",
                      vis, b, g, r, cellCol(gPos), cellRow(gPos), gHeading);
    }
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

    // 2. CALIB (500 ms non-blocking gyro-Z bias zeroing)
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
            gRefYawDeg    = 0.0f;
            gPrevYawDeg   = 0.0f;
            gYawRateDps   = 0.0f;
            gTargetYawDeg = 0.0f;
            gStateT0      = now;
            gLastTickMs   = now;
            gState        = St::ARMED;
            hal::ui::setRgb(0, 50, 0);  // Green = armed
            Console.printf("[S2] ARMED: hands clear (1.5 s) [biasZ=%.2f, n=%lu]\r\n",
                          meanZ, static_cast<unsigned long>(gCalCount));
        }
        return;
    }

    // 3. 50 Hz control tick
    if (now - gLastTickMs < cfg::S2_LOOP_MS) {
        return;
    }
    float dt = clampf(static_cast<float>(now - gLastTickMs) / 1000.0f, 0.001f, 0.1f);
    gLastTickMs = now;

    pollAllTof();
    float yawDeg = hal::sensors::imu::updateYaw();
    float instRate = wrap180(yawDeg - gPrevYawDeg) / dt;
    gYawRateDps = 0.5f * gYawRateDps + 0.5f * instRate;
    gPrevYawDeg = yawDeg;

    if (isDriveState(gState) && (now - gRunT0 > cfg::S2_MAX_RUN_MS)) {
        requestStop("max run time");
        return;
    }

    // 4. ARMED (1.5 s hand clearance)
    if (gState == St::ARMED) {
        if (now - gStateT0 >= cfg::S1_HAND_CLEAR_MS) {
            hal::sensors::imu::resetYaw();
            gRefYawDeg    = 0.0f;
            gPrevYawDeg   = 0.0f;
            gYawRateDps   = 0.0f;
            gTargetYawDeg = 0.0f;
            gRunT0        = now;
            gStateT0      = now;
            gState        = St::OBSERVE;
            Console.printf("[S2] GO! Starting maze exploration at (0,0)\r\n");
        }
        return;
    }

    // 5. State machine
    if (gState == St::ENTER_CELL) {
        updateStallWatch(now);
        float travelled = odomMm() - gDriveStartMm;
        float rem = gDriveTargetMm - travelled;
        if (gTof[0].value < cfg::S2_FRONT_USE_MM) {
            float fRem = static_cast<float>(gTof[0].value) - cfg::S2_FRONT_STOP_MM;
            if (fRem < rem) rem = fRem;
        }
        if (rem <= 5.0f || travelled >= gDriveTargetMm + 40.0f || (now - gStateT0 > cfg::S2_CELL_TIMEOUT_MS)) {
            stopDriveImmediate();
            gState   = St::OBSERVE;
            gStateT0 = now;
            return;
        }
        driveStraightWithWalls(rem, yawDeg, dt);
    } else if (gState == St::OBSERVE) {
        stopDriveImmediate();
        if (now - gStateT0 < cfg::S2_OBSERVE_SETTLE_MS) {
            return;
        }
        observeCurrentCell();
        int res = planNext();
        if (res == 0) {
            dispatchNextOrObserve(now);
        } else {
            // Arrived at end cell (compute & print clues if not already printed when GOTO_END began)
            if (!gCluesReady) {
                computeAndSaveClues();
                printMap();
            } else {
                Console.printf("[S2] Arrived at EndCell (%d,%d)! Clues already saved to NVS.\r\n",
                               cellCol(gEndCell), cellRow(gEndCell));
            }
            uint8_t exitDir = (gExitDoorDir >= 0) ? static_cast<uint8_t>(gExitDoorDir) : DIR_N;
            gHeading      = exitDir;
            gTargetYawDeg = headingTargetYaw(exitDir);
            resetTurnController();
            gStateT0      = now;
            gState        = St::EXIT_TURN;
            Console.printf("[S2] Aligning to exit door (dir=%u, uncounted turn)...\r\n", exitDir);
        }
    } else if (gState == St::TURN) {
        bool done = false;
        driveTurnPid(gTargetYawDeg, yawDeg, dt, done);
        if (done || (now - gStateT0 > cfg::S2_TURN_TIMEOUT_MS)) {
            stopDriveImmediate();
            gStateT0 = now;
            gState   = St::POST_TURN;
            return;
        }
    } else if (gState == St::POST_TURN) {
        // Wait 110 ms while stopped so 3-sample ToF median filters flush all turn-sweep values
        stopDriveImmediate();
        if (now - gStateT0 >= cfg::S2_POST_TURN_MS) {
            dispatchNextOrObserve(now);
        }
        return;
    } else if (gState == St::DRIVE_CELL) {
        updateStallWatch(now);
        float travelled = odomMm() - gDriveStartMm;
        int16_t fSafe   = frontSafeMm();

        // Zero-lag dead-front wall guard ACTIVE FROM travelled = 0 mm!
        if (fSafe <= static_cast<int16_t>(cfg::S2_FRONT_STOP_MM + 4.0f)) {
            stopDriveImmediate();
            if (travelled < 110.0f) {
                Console.printf("[S2] STOP-FRONT early (F0=%d trav=%.0f mm), staying in (%d,%d)\r\n",
                               fSafe, travelled, cellCol(gPos), cellRow(gPos));
                gActCount = gActIdx = 0;
                gState    = St::OBSERVE;
                gStateT0  = now;
                return;
            }
            int nb = neighborCell(gPos, gHeading);
            if (nb >= 0) gPos = nb;
            applyWallYawCorrection(travelled, yawDeg);
            // If stopped too close (< 36 mm), back off gently via ALIGN_FRONT before turning!
            if (fabsf(static_cast<float>(fSafe) - cfg::S2_FRONT_STOP_MM) > cfg::S2_FRONT_ALIGN_TOL_MM) {
                gAlignTargetF0Mm = cfg::S2_FRONT_STOP_MM;
                gAlignErrInt     = 0.0f;
                gSettleCount     = 0;
                gStateT0         = now;
                gState           = St::ALIGN_FRONT;
                Console.printf("[S2] FRONT-ALIGN (0-cell) F0=%d -> %.0f mm\r\n", fSafe, gAlignTargetF0Mm);
            } else {
                enterSquareOrNext(yawDeg, now);
            }
            return;
        }

        // Active unhook recovery: frees pinched front corner posts OR caught caster/rear-corner/paper-seam stalls!
        bool cornerPinched = (gTof[1].value < 42) || (gTof[2].value < 42);
        bool hardStall     = (gStallBoost >= 28.0f);
        if (((gStallBoost >= 14.0f && cornerPinched) || hardStall) && gUnhookCount < 2U) {
            stopDriveImmediate();
            // Steer away from closer front diagonal (or closer side wall on hard stall)
            if (cornerPinched) {
                gUnhookSteer = (gTof[1].value < gTof[2].value) ? 1.0f : -1.0f;
            } else {
                gUnhookSteer = (gTof[3].value < gTof[4].value) ? 1.0f : -1.0f;
            }
            ++gUnhookCount;
            gStallBoost  = 0.0f;
            gAlignSubT0  = now;
            gState       = St::UNHOOK;
            Console.printf("[S2] UNHOOK #%u (%s, FL=%d FR=%d L=%d R=%d trav=%.0f): backing off...\r\n",
                           gUnhookCount, cornerPinched ? "corner" : "stall",
                           gTof[1].value, gTof[2].value, gTof[3].value, gTof[4].value, travelled);
            return;
        }

        // Track continuous side walls to zero gyro drift even without front walls
        updateWallYawTrack(travelled, yawDeg);

        // Layer 2: Mid-cell side-wall edge longitudinal reset (kills drift in open-front corridors!)
        trySideEdgeSnap(travelled);

        float rem = gDriveTargetMm - travelled;
        // Layer 3: Front-wall longitudinal lock (uses zero-lag fSafe so robot decelerates & stops BEFORE wall!)
        if (fSafe < cfg::S2_FRONT_USE_MM) {
            float fRem = static_cast<float>(fSafe) - cfg::S2_FRONT_STOP_MM;
            if (travelled > 80.0f || fRem < rem) {
                rem = fRem;
            }
        }
        // Sample downward floor color during the final 90 mm of cell entry
        if (travelled > gDriveTargetMm - 90.0f) {
            sampleApproachColor();
        }
        bool timedOut = (now - gStateT0 > cfg::S2_CELL_TIMEOUT_MS);
        if (rem <= 5.0f || travelled >= gDriveTargetMm + 55.0f || timedOut) {
            stopDriveImmediate();
            // Never desync map position if we timed out without even crossing halfway into the next cell!
            if (timedOut && travelled < 140.0f) {
                Console.printf("[S2] WARN: DRIVE_CELL stalled short (trav=%.0f mm), staying in (%d,%d) & re-observing\r\n",
                               travelled, cellCol(gPos), cellRow(gPos));
                gActCount = gActIdx = 0;
                gState    = St::OBSERVE;
                gStateT0  = now;
                return;
            }
            int nb = neighborCell(gPos, gHeading);
            if (nb >= 0) {
                gPos = nb;
            }
            applyWallYawCorrection(travelled, yawDeg);

            // Layer 3b: Perpendicular front-wall encoder drift reset (works 0 cells ahead = 42 mm AND 1 cell ahead = 292 mm!)
            int16_t fCheck = frontSafeMm();
            bool near0Cell = (fCheck >= 15 && fCheck < 155);
            bool near1Cell = (fCheck >= 245 && fCheck <= 345);
            if (near0Cell || near1Cell) {
                float tgtF0 = near0Cell ? cfg::S2_FRONT_STOP_MM : cfg::S2_FRONT_1CELL_MM;
                if (fabsf(static_cast<float>(fCheck) - tgtF0) > cfg::S2_FRONT_ALIGN_TOL_MM) {
                    gAlignTargetF0Mm = tgtF0;
                    gAlignErrInt     = 0.0f;
                    gSettleCount     = 0;
                    gStateT0         = now;
                    gState           = St::ALIGN_FRONT;
                    Console.printf("[S2] FRONT-ALIGN (%s) F0=%d -> %.0f mm\r\n",
                                   near0Cell ? "0-cell" : "1-cell", fCheck, gAlignTargetF0Mm);
                    return;
                }
            }
            enterSquareOrNext(yawDeg, now);
            return;
        }
        driveStraightWithWalls(rem, yawDeg, dt);
    } else if (gState == St::UNHOOK) {
        // Reverse ~55 mm while curving strongly away from pinched post, then re-align heading & resume
        uint32_t dtU = now - gAlignSubT0;
        if (dtU < 380UL) {
            // Backing up: slower left wheel curves rear left -> swings nose RIGHT (away from FL post)
            gTgtL = (gUnhookSteer > 0.0f) ? -125.0f : -160.0f;
            gTgtR = (gUnhookSteer > 0.0f) ? -160.0f : -125.0f;
        } else if (dtU < 480UL) {
            stopDriveImmediate();
        } else {
            resetStallWatch(now);
            gStateT0 = now;
            gState   = St::DRIVE_CELL;
            return;
        }
    } else if (gState == St::ALIGN_FRONT) {
        // Smooth PI creep using zero-lag F0 to center cleanly at 42 mm (0-cell) or 292 mm (1-cell) +/- 4 mm
        int16_t fNow = gRawTof[0];
        float errMm  = static_cast<float>(fNow) - gAlignTargetF0Mm;
        if (fNow < 10 || fabsf(errMm) > 75.0f || (now - gStateT0 > 1400UL)) {
            stopDriveImmediate();
            enterSquareOrNext(yawDeg, now);
            return;
        }
        if (fabsf(errMm) <= 4.0f) {
            stopDriveImmediate();
            if (++gSettleCount >= 3U) {
                enterSquareOrNext(yawDeg, now);
            }
            return;
        }
        gSettleCount = 0;
        gAlignErrInt = clampf(gAlignErrInt + errMm * dt, -15.0f, 15.0f);
        float u   = 0.8f * errMm + 2.0f * gAlignErrInt;
        float dir = (u > 0.0f) ? 1.0f : -1.0f;
        float pwm = clampf(124.0f + fabsf(u), 124.0f, 146.0f);
        // Hold heading straight while creeping forward/backward
        float hErr   = wrap180(gTargetYawDeg - yawDeg);
        float hSteer = clampf(1.5f * hErr, -16.0f, 16.0f);
        gTgtL = dir * pwm - hSteer;
        gTgtR = dir * pwm + hSteer;
    } else if (gState == St::SQUARE) {
        // Layer 4: Front-wall FL == FR pulse squaring + gyro heading reference reset
        int16_t diffMm = static_cast<int16_t>(gTof[2].value - gTof[1].value);  // FR - FL
        float yawDelta = fabsf(wrap180(yawDeg - gSquareStartYaw));

        if (yawDelta > cfg::S2_SQUARE_MAX_DEG || (now - gStateT0 > 1400UL) || gAlignPulses >= 6U) {
            stopDriveImmediate();
            dispatchNextOrObserve(now);
            return;
        }

        if (!gAlignPulsing) {
            gTgtL = gTgtR = 0.0f;
            if (now - gAlignSubT0 < 95UL) {
                return;  // Wait for fresh FL/FR readings while stopped
            }
            if (abs(diffMm) <= cfg::S2_SQUARE_TOL_MM) {
                stopDriveImmediate();
                float newRef = wrap180(yawDeg + static_cast<float>(gHeading) * 90.0f);
                if (fabsf(wrap180(newRef - gRefYawDeg)) <= cfg::S2_SQUARE_MAX_DEG) {
                    gRefYawDeg = newRef;
                    Console.printf("[S2] SQUARED (FL=%d FR=%d) -> refYaw=%+.1f\r\n",
                                   gTof[1].value, gTof[2].value, gRefYawDeg);
                }
                dispatchNextOrObserve(now);
                return;
            }
            // If FR > FL, right corner is farther -> rotate CCW (+1)
            gAlignDir        = (diffMm > 0) ? 1.0f : -1.0f;
            gAlignPulseDurMs = static_cast<uint32_t>(lroundf(clampf(25.0f + fabsf(static_cast<float>(diffMm)) * 1.1f, 35.0f, 80.0f)));
            ++gAlignPulses;
            gAlignPulsing    = true;
            gAlignSubT0      = now;
            gTgtL = -gAlignDir * cfg::S2_TURN_TRIM_PWM;
            gTgtR =  gAlignDir * cfg::S2_TURN_TRIM_PWM;
        } else {
            if ((now - gAlignSubT0 >= gAlignPulseDurMs) || (abs(diffMm) <= cfg::S2_SQUARE_TOL_MM)) {
                stopDriveImmediate();
                gAlignPulsing = false;
                gAlignSubT0   = now;
            } else {
                gTgtL = -gAlignDir * cfg::S2_TURN_TRIM_PWM;
                gTgtR =  gAlignDir * cfg::S2_TURN_TRIM_PWM;
            }
        }
    } else if (gState == St::EXIT_TURN) {
        bool done = false;
        driveTurnPid(gTargetYawDeg, yawDeg, dt, done);
        if (done || (now - gStateT0 > cfg::S2_TURN_TIMEOUT_MS)) {
            stopDriveImmediate();
            resetStallWatch(now);
            gDriveStartMm  = odomMm();
            gDriveTargetMm = 220.0f;  // Clear exit door onto Section 3 transition corridor
            gStateT0       = now;
            gState         = St::EXIT_DRIVE;
            Console.printf("[S2] Driving out through exit door into Section 3 corridor...\r\n");
            return;
        }
    } else if (gState == St::EXIT_DRIVE) {
        updateStallWatch(now);
        float travelled = odomMm() - gDriveStartMm;
        float rem = gDriveTargetMm - travelled;
        if (rem <= 5.0f || gTof[0].value < 55 || (now - gStateT0 > 2500UL)) {
            stopDriveImmediate();
            gCompleted = true;
            gState     = St::IDLE;
            hal::ui::setRgb(0, 50, 0);
            Console.printf("[S2] COMPLETE! Exited maze in %.1f s. Ready for Section 3!\r\n",
                          static_cast<float>(now - gRunT0) * 0.001f);
            return;
        }
        driveStraightWithWalls(rem, yawDeg, dt);
    }

    // 6. Smooth ramp-UP for cruise, DIRECT PID output for turns/align/unhook, INSTANT brake on stop!
    if (isDriveState(gState)) {
        if (gTgtL == 0.0f && gTgtR == 0.0f) {
            stopDriveImmediate();
        } else if (isDirectControlMode()) {
            gAppL = gTgtL;
            gAppR = gTgtR;
            hal::drive::setMotors(toDuty(gAppL), toDuty(gAppR), cfg::S2_MOTOR_WATCHDOG_MS);
        } else {
            float maxStep = cfg::S2_RAMP_PWM_PER_S * dt;
            auto applyRamp = [maxStep](float cur, float tgt) -> float {
                if (tgt == 0.0f || (cur * tgt < 0.0f)) {
                    return 0.0f;  // Instant brake before reversing
                }
                if (fabsf(tgt) < fabsf(cur)) {
                    return tgt;   // Instant deceleration (no sluggish coasting)
                }
                return rampToward(cur, tgt, maxStep);
            };
            gAppL = applyRamp(gAppL, gTgtL);
            gAppR = applyRamp(gAppR, gTgtR);
            hal::drive::setMotors(toDuty(gAppL), toDuty(gAppR), cfg::S2_MOTOR_WATCHDOG_MS);
        }
    }

    // 7. 4 Hz telemetry log
    if (now - gLastLogMs >= cfg::S2_LOG_MS) {
        gLastLogMs = now;
        printStatusLog(yawDeg);
    }
}

}  // namespace section2
