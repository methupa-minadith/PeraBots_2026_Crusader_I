#include "section_obstacle.h"

#include <Arduino.h>
#include "wifi_serial.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "hal_drive.h"
#include "hal_sensors.h"
#include "hal_ui.h"
#include "pins.h"
#include "robot_settings.h"

namespace section1 {

namespace {

inline constexpr float kPi      = 3.14159265f;
inline constexpr float kTwoPi   = 6.28318531f;
inline constexpr float kDeg2Rad = kPi / 180.0f;
inline constexpr float kRad2Deg = 180.0f / kPi;

inline constexpr int   kNX = cfg::S1_GRID_NX;
inline constexpr int   kNY = cfg::S1_GRID_NY;
inline constexpr int   kN  = kNX * kNY;  // 98 * 49 = 4802 cells

// Log-odds scaled x10 (matches nav_s1.py: +2.0, -0.2, [+4.0..-2.0], occ on=1.0 off=0.5)
inline constexpr int8_t kHitInc  = 20;
inline constexpr int8_t kFreeDec = 2;
inline constexpr int8_t kLogMax  = 40;
inline constexpr int8_t kLogMin  = -20;
inline constexpr int8_t kOccOn   = 10;
inline constexpr int8_t kOccOff  = 5;

enum class St {
    IDLE,
    CALIB,
    ARMED,
    PLAN,
    FOLLOW,
    SCAN,
    REVERSE,
    ALIGN,
    GATE
};

struct SensorGeom {
    float sx;
    float sy;
    float angle;  // rad in robot frame (+CCW)
};

inline constexpr SensorGeom kSensGeom[TOF_COUNT] = {
    {cfg::S1_SENS_F0_X_M, cfg::S1_SENS_F0_Y_M,  0.0f},            // 0: F0
    {cfg::S1_SENS_FL_X_M, cfg::S1_SENS_FL_Y_M,  kPi * 0.25f},     // 1: FL+45
    {cfg::S1_SENS_FR_X_M, cfg::S1_SENS_FR_Y_M, -kPi * 0.25f},     // 2: FR-45
    {cfg::S1_SENS_L_X_M,  cfg::S1_SENS_L_Y_M,   kPi * 0.5f},      // 3: L+90
    {cfg::S1_SENS_R_X_M,  cfg::S1_SENS_R_Y_M,  -kPi * 0.5f},      // 4: R-90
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

struct Offset2D {
    int8_t dx;
    int8_t dy;
};

struct SoftOffset {
    int8_t  dx;
    int8_t  dy;
    uint8_t w;
};

// Precomputed inflation masks
Offset2D   gHardOffs[80];
int        gHardOffCount = 0;
Offset2D   gRelaxedOffs[48];
int        gRelaxedOffCount = 0;
SoftOffset gSoftOffs[220];
int        gSoftOffCount = 0;
bool       gTablesReady = false;

// Occupancy grid (~38 KB)
int8_t   gLogOdds[kN];
uint8_t  gOcc[kN];
uint8_t  gStatic[kN];
uint8_t  gHard[kN];
uint8_t  gHardRelaxed[kN];
uint16_t gSoft[kN];
uint8_t  gGoal[kN];
float    gGoalCx = 0.0f;
float    gGoalCy = 0.0f;

// A* scratch (~72 KB, static, zero heap allocation)
float    gCost[kN];
int16_t  gParent[kN];
uint8_t  gClosed[kN];
float    gHeapF[kN];
uint16_t gHeapCell[kN];
int16_t  gHeapPos[kN];
int      gHeapSize = 0;

// Smoothed waypoint path
inline constexpr int kMaxPathCells = 512;
inline constexpr int kMaxWaypoints = 96;
uint16_t gRawCells[kMaxPathCells];
uint16_t gSmoothCells[kMaxWaypoints];
float    gWpX[kMaxWaypoints];
float    gWpY[kMaxWaypoints];
int      gWpCount = 0;
int      gWpSeg   = 0;

// State & sensor buffers
St        gState     = St::IDLE;
bool      gCompleted = false;
TofFilter gTof[TOF_COUNT];

// Odometry
float   gX       = cfg::S1_START_X_M;
float   gY       = cfg::S1_START_Y_M;
float   gTh      = cfg::S1_START_TH_RAD;
int32_t gPrevEncL = 0;
int32_t gPrevEncR = 0;
bool    gOdomInit = false;

// Navigation bookkeeping
bool     gTurning       = false;
uint32_t gLastReplanMs  = 0;
uint16_t gReplanCount   = 0;
uint8_t  gPlanFail      = 0;
uint8_t  gStuckCount    = 0;
float    gProgRefX      = 0.0f;
float    gProgRefY      = 0.0f;
float    gProgRefTh     = 0.0f;
uint32_t gProgT0        = 0;
float    gScanAcc       = 0.0f;
float    gScanPrevTh    = 0.0f;
uint32_t gScanT0        = 0;
uint32_t gRevT0         = 0;
uint32_t gRevDurMs      = cfg::S1_REVERSE_MS;
bool     gRevThenScan   = false;
uint8_t  gAlignStable   = 0;

// Floor color tracking for Section 1 -> Section 2 transition
const char* gLastFloor      = "?";
uint8_t     gGateColorHits  = 0;
uint8_t     gColorTickDiv   = 0;

// Timing & calibration
uint32_t gLastTickMs      = 0;
uint32_t gLastLogMs       = 0;
uint32_t gCalStartMs      = 0;
uint32_t gArmT0           = 0;
uint32_t gRunT0           = 0;
int64_t  gCalSumZ         = 0;
uint32_t gCalCount        = 0;

// Applied / target PWM on 0..255 scale
float gTgtL = 0.0f;
float gTgtR = 0.0f;
float gAppL = 0.0f;
float gAppR = 0.0f;

// Battery monitoring
float    gVbat            = 0.0f;
uint32_t gLastBattCheckMs = 0;
uint32_t gLastBattWarnMs  = 0;
bool     gBattWarnedOnce  = false;

// ============================================================================
// Math & Helper Functions
// ============================================================================
float clampf(float v, float lo, float hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

int clampi(int v, int lo, int hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

float wrapPi(float a) {
    while (a > kPi)  a -= kTwoPi;
    while (a <= -kPi) a += kTwoPi;
    return a;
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

float mapNormalizedToPwm(float u) {
    float au = fabsf(u);
    if (au < 0.03f) {
        return 0.0f;
    }
    if (au > 1.0f) {
        au = 1.0f;
    }
    float mag = cfg::S1_MIN_MOVE_PWM + au * (cfg::S1_MAX_DRIVE_PWM - cfg::S1_MIN_MOVE_PWM);
    return (u >= 0.0f) ? mag : -mag;
}

void setDriveTargetsVW(float vU, float wU) {
    // Positive wU = CCW (left turn): slows left, speeds right
    float uL = vU - wU;
    float uR = vU + wU;
    float m = fmaxf(fabsf(uL), fabsf(uR));
    if (m > 1.0f) {
        uL /= m;
        uR /= m;
    }
    gTgtL = mapNormalizedToPwm(uL);
    gTgtR = mapNormalizedToPwm(uR);
}

// ============================================================================
// Occupancy Grid & Inflation
// ============================================================================
void initTables() {
    if (gTablesReady) {
        return;
    }

    auto fillCircle = [](float radiusM, Offset2D* out, int maxOut) -> int {
        int rCells = static_cast<int>(ceilf(radiusM / cfg::S1_GRID_RES_M));
        int cnt = 0;
        for (int dy = -rCells; dy <= rCells; ++dy) {
            for (int dx = -rCells; dx <= rCells; ++dx) {
                float d = hypotf(static_cast<float>(dx), static_cast<float>(dy)) * cfg::S1_GRID_RES_M;
                if (d <= radiusM && cnt < maxOut) {
                    out[cnt++] = {static_cast<int8_t>(dx), static_cast<int8_t>(dy)};
                }
            }
        }
        return cnt;
    };

    gHardOffCount    = fillCircle(cfg::S1_HARD_R_M,         gHardOffs,    static_cast<int>(sizeof(gHardOffs) / sizeof(gHardOffs[0])));
    gRelaxedOffCount = fillCircle(cfg::S1_HARD_RELAXED_R_M, gRelaxedOffs, static_cast<int>(sizeof(gRelaxedOffs) / sizeof(gRelaxedOffs[0])));

    int rSoft = static_cast<int>(ceilf(cfg::S1_SOFT_R_M / cfg::S1_GRID_RES_M));
    gSoftOffCount = 0;
    for (int dy = -rSoft; dy <= rSoft; ++dy) {
        for (int dx = -rSoft; dx <= rSoft; ++dx) {
            float d = hypotf(static_cast<float>(dx), static_cast<float>(dy)) * cfg::S1_GRID_RES_M;
            if (d <= cfg::S1_SOFT_R_M && gSoftOffCount < static_cast<int>(sizeof(gSoftOffs) / sizeof(gSoftOffs[0]))) {
                float norm = 1.0f - (d / cfg::S1_SOFT_R_M);
                uint8_t w = static_cast<uint8_t>(lroundf(100.0f * norm * norm));
                if (w > 0) {
                    gSoftOffs[gSoftOffCount++] = {static_cast<int8_t>(dx), static_cast<int8_t>(dy), w};
                }
            }
        }
    }

    // Goal strip just below the Section 1 -> Section 2 transition gate
    memset(gGoal, 0, sizeof(gGoal));
    for (int iy = 0; iy < kNY; ++iy) {
        for (int ix = 0; ix < kNX; ++ix) {
            float cx = (static_cast<float>(ix) + 0.5f) * cfg::S1_GRID_RES_M;
            float cy = (static_cast<float>(iy) + 0.5f) * cfg::S1_GRID_RES_M;
            if (fabsf(cx - cfg::S1_GATE_CX_M) <= 0.055f && cy >= 0.94f && cy <= 1.06f) {
                gGoal[iy * kNX + ix] = 1;
            }
        }
    }
    gGoalCx = cfg::S1_GATE_CX_M / cfg::S1_GRID_RES_M - 0.5f;
    gGoalCy = 1.00f / cfg::S1_GRID_RES_M - 0.5f;

    gTablesReady = true;
}

void setCellOcc(int idx, bool occupied) {
    uint8_t newVal = occupied ? 1U : 0U;
    if (gOcc[idx] == newVal) {
        return;
    }
    gOcc[idx] = newVal;
    int ix = idx % kNX;
    int iy = idx / kNX;

    for (int k = 0; k < gHardOffCount; ++k) {
        int x = ix + gHardOffs[k].dx;
        int y = iy + gHardOffs[k].dy;
        if (x >= 0 && x < kNX && y >= 0 && y < kNY) {
            int n = y * kNX + x;
            if (occupied) {
                if (gHard[n] < 255U) ++gHard[n];
            } else {
                if (gHard[n] > 0U) --gHard[n];
            }
        }
    }
    for (int k = 0; k < gRelaxedOffCount; ++k) {
        int x = ix + gRelaxedOffs[k].dx;
        int y = iy + gRelaxedOffs[k].dy;
        if (x >= 0 && x < kNX && y >= 0 && y < kNY) {
            int n = y * kNX + x;
            if (occupied) {
                if (gHardRelaxed[n] < 255U) ++gHardRelaxed[n];
            } else {
                if (gHardRelaxed[n] > 0U) --gHardRelaxed[n];
            }
        }
    }
    for (int k = 0; k < gSoftOffCount; ++k) {
        int x = ix + gSoftOffs[k].dx;
        int y = iy + gSoftOffs[k].dy;
        if (x >= 0 && x < kNX && y >= 0 && y < kNY) {
            int n = y * kNX + x;
            uint16_t w = gSoftOffs[k].w;
            if (occupied) {
                uint32_t s = static_cast<uint32_t>(gSoft[n]) + w;
                gSoft[n] = (s > 65535U) ? 65535U : static_cast<uint16_t>(s);
            } else {
                gSoft[n] = (gSoft[n] > w) ? static_cast<uint16_t>(gSoft[n] - w) : 0U;
            }
        }
    }
}

void buildStaticMap() {
    initTables();
    memset(gLogOdds,     0, sizeof(gLogOdds));
    memset(gOcc,         0, sizeof(gOcc));
    memset(gStatic,      0, sizeof(gStatic));
    memset(gHard,        0, sizeof(gHard));
    memset(gHardRelaxed, 0, sizeof(gHardRelaxed));
    memset(gSoft,        0, sizeof(gSoft));

    struct Rect { float x0, x1, y0, y1; };
    const Rect rects[5] = {
        {-0.006f,                   0.006f,                     -0.01f,                    cfg::S1_FIELD_H_M},          // Left
        {cfg::S1_FIELD_W_M - 0.006f, cfg::S1_FIELD_W_M + 0.006f, -0.01f,                    cfg::S1_FIELD_H_M},          // Right
        {-0.01f,                    cfg::S1_FIELD_W_M,          -0.006f,                   0.006f},                     // Bottom
        {-0.006f,                   cfg::S1_GATE_X0_M,          cfg::S1_FIELD_H_M - 0.006f, cfg::S1_FIELD_H_M + 0.006f}, // Top-left
        {cfg::S1_GATE_X1_M,         cfg::S1_FIELD_W_M + 0.006f, cfg::S1_FIELD_H_M - 0.006f, cfg::S1_FIELD_H_M + 0.006f}, // Top-right
    };

    constexpr float kEps = 0.004f;
    for (int iy = 0; iy < kNY; ++iy) {
        for (int ix = 0; ix < kNX; ++ix) {
            float x0 = static_cast<float>(ix) * cfg::S1_GRID_RES_M;
            float x1 = x0 + cfg::S1_GRID_RES_M;
            float y0 = static_cast<float>(iy) * cfg::S1_GRID_RES_M;
            float y1 = y0 + cfg::S1_GRID_RES_M;
            for (const Rect& r : rects) {
                if ((fminf(x1, r.x1) - fmaxf(x0, r.x0) > kEps) &&
                    (fminf(y1, r.y1) - fmaxf(y0, r.y0) > kEps)) {
                    int idx = iy * kNX + ix;
                    gStatic[idx]  = 1;
                    gLogOdds[idx] = kLogMax;
                    break;
                }
            }
        }
    }
    for (int i = 0; i < kN; ++i) {
        if (gStatic[i] != 0) {
            setCellOcc(i, true);
        }
    }
}

void forgetDynamicObstacles() {
    for (int i = 0; i < kN; ++i) {
        if (gStatic[i] == 0) {
            if (gOcc[i] != 0) {
                setCellOcc(i, false);
            }
            gLogOdds[i] = 0;
        }
    }
}

// ============================================================================
// Odometry, Wall-Snap & Raycast Map Update
// ============================================================================
void updateOdometry(float yawDeg) {
    int32_t eL = hal::drive::encLeft();
    int32_t eR = hal::drive::encRight();
    float newTh = wrapPi(cfg::S1_START_TH_RAD + yawDeg * kDeg2Rad);

    if (!gOdomInit) {
        gPrevEncL = eL;
        gPrevEncR = eR;
        gTh       = newTh;
        gOdomInit = true;
        return;
    }

    int32_t dL = eL - gPrevEncL;
    int32_t dR = eR - gPrevEncR;
    gPrevEncL = eL;
    gPrevEncR = eR;

    float dsM = (static_cast<float>(dL + dR) * 0.5f) / (cfg::COUNTS_PER_MM * 1000.0f);
    float mid = wrapPi(gTh + wrapPi(newTh - gTh) * 0.5f);
    gX += dsM * cosf(mid);
    gY += dsM * sinf(mid);
    gTh = newTh;
}

void wallCorrect() {
    float c = cosf(gTh);
    float s = sinf(gTh);

    for (uint8_t i = 0; i < TOF_COUNT; ++i) {
        if (!hal::sensors::tof::present(i)) {
            continue;
        }
        int16_t mm = gTof[i].value;
        if (mm < 25 || mm >= static_cast<int16_t>(cfg::S1_MAX_HIT_RANGE_M * 1000.0f)) {
            continue;
        }
        float d = static_cast<float>(mm) * 0.001f;
        const SensorGeom& g = kSensGeom[i];
        float wx  = gX + c * g.sx - s * g.sy;
        float wy  = gY + s * g.sx + c * g.sy;
        float ang = gTh + g.angle;
        float ux  = cosf(ang);
        float uy  = sinf(ang);
        float hx  = wx + ux * d;
        float hy  = wy + uy * d;

        if (fabsf(ux) > 0.94f && hy > 0.04f && hy < cfg::S1_FIELD_H_M - 0.04f) {
            float wallX = (ux < 0.0f) ? cfg::S1_WALL_IN_M : (cfg::S1_FIELD_W_M - cfg::S1_WALL_IN_M);
            float err = (wallX - d * ux) - wx;
            if (fabsf(err) < cfg::S1_WALL_SNAP_TOL_M) {
                gX += cfg::S1_WALL_SNAP_ALPHA * err;
            }
        }
        if (fabsf(uy) > 0.94f && hx > 0.04f && hx < cfg::S1_FIELD_W_M - 0.04f) {
            bool ok = true;
            if (uy > 0.0f) {
                ok = (hx < cfg::S1_GATE_X0_M - 0.02f) || (hx > cfg::S1_GATE_X1_M + 0.02f);
            }
            if (ok) {
                float wallY = (uy < 0.0f) ? cfg::S1_WALL_IN_M : (cfg::S1_FIELD_H_M - cfg::S1_WALL_IN_M);
                float err = (wallY - d * uy) - wy;
                if (fabsf(err) < cfg::S1_WALL_SNAP_TOL_M) {
                    gY += cfg::S1_WALL_SNAP_ALPHA * err;
                }
            }
        }
    }
}

void mapUpdate() {
    float c = cosf(gTh);
    float s = sinf(gTh);
    constexpr float kStep = cfg::S1_GRID_RES_M * 0.5f;

    for (uint8_t si = 0; si < TOF_COUNT; ++si) {
        if (!hal::sensors::tof::present(si)) {
            continue;
        }
        int16_t mm = gTof[si].value;
        float distM = static_cast<float>(mm) * 0.001f;
        bool hit = (mm > 15) && (distM < cfg::S1_MAX_HIT_RANGE_M);
        float rayLen = hit ? distM : cfg::S1_MAX_FREE_RANGE_M;

        const SensorGeom& g = kSensGeom[si];
        float wx  = gX + c * g.sx - s * g.sy;
        float wy  = gY + s * g.sx + c * g.sy;
        float ang = gTh + g.angle;
        float ux  = cosf(ang);
        float uy  = sinf(ang);

        int steps = static_cast<int>(rayLen / kStep);
        int lastIdx = -1;
        for (int k = 0; k <= steps; ++k) {
            float tt = static_cast<float>(k) * kStep;
            if (hit && tt > distM - cfg::S1_GRID_RES_M * 0.6f) {
                break;
            }
            int ix = static_cast<int>(floorf((wx + ux * tt) / cfg::S1_GRID_RES_M));
            int iy = static_cast<int>(floorf((wy + uy * tt) / cfg::S1_GRID_RES_M));
            if (ix < 0 || ix >= kNX || iy < 0 || iy >= kNY) {
                break;
            }
            int idx = iy * kNX + ix;
            if (idx == lastIdx || gStatic[idx] != 0) {
                lastIdx = idx;
                continue;
            }
            lastIdx = idx;
            int v = static_cast<int>(gLogOdds[idx]) - kFreeDec;
            gLogOdds[idx] = static_cast<int8_t>(v < kLogMin ? kLogMin : v);
            if (gOcc[idx] != 0 && gLogOdds[idx] < kOccOff) {
                setCellOcc(idx, false);
            }
        }

        if (hit && distM > 0.02f) {
            int ix = static_cast<int>(floorf((wx + ux * distM) / cfg::S1_GRID_RES_M));
            int iy = static_cast<int>(floorf((wy + uy * distM) / cfg::S1_GRID_RES_M));
            if (ix >= 0 && ix < kNX && iy >= 0 && iy < kNY) {
                int idx = iy * kNX + ix;
                if (gStatic[idx] == 0) {
                    int v = static_cast<int>(gLogOdds[idx]) + kHitInc;
                    gLogOdds[idx] = static_cast<int8_t>(v > kLogMax ? kLogMax : v);
                    if (gOcc[idx] == 0 && gLogOdds[idx] >= kOccOn) {
                        setCellOcc(idx, true);
                    }
                }
            }
        }
    }
}

// ============================================================================
// A* Pathfinding & Bresenham Path Smoothing
// ============================================================================
bool isCellBlocked(int idx, int strictLevel, int sx, int sy) {
    if (gOcc[idx] != 0) {
        return true;
    }
    if (strictLevel == 2 && gHard[idx] != 0) {
        int ix = idx % kNX;
        int iy = idx / kNX;
        return (abs(ix - sx) > 4) || (abs(iy - sy) > 4);
    }
    if (strictLevel == 1 && gHardRelaxed[idx] != 0) {
        int ix = idx % kNX;
        int iy = idx / kNX;
        return (abs(ix - sx) > 3) || (abs(iy - sy) > 3);
    }
    return false;
}

void heapSwap(int a, int b) {
    float tf = gHeapF[a]; gHeapF[a] = gHeapF[b]; gHeapF[b] = tf;
    uint16_t tc = gHeapCell[a]; gHeapCell[a] = gHeapCell[b]; gHeapCell[b] = tc;
    gHeapPos[gHeapCell[a]] = static_cast<int16_t>(a);
    gHeapPos[gHeapCell[b]] = static_cast<int16_t>(b);
}

void heapSiftUp(int i) {
    while (i > 0) {
        int p = (i - 1) >> 1;
        if (gHeapF[i] < gHeapF[p]) {
            heapSwap(i, p);
            i = p;
        } else {
            break;
        }
    }
}

void heapSiftDown(int i) {
    while (true) {
        int l = (i << 1) + 1;
        int r = l + 1;
        int best = i;
        if (l < gHeapSize && gHeapF[l] < gHeapF[best]) best = l;
        if (r < gHeapSize && gHeapF[r] < gHeapF[best]) best = r;
        if (best != i) {
            heapSwap(i, best);
            i = best;
        } else {
            break;
        }
    }
}

void heapPushOrDecrease(uint16_t cell, float f) {
    int16_t pos = gHeapPos[cell];
    if (pos < 0) {
        int i = gHeapSize++;
        gHeapF[i]      = f;
        gHeapCell[i]   = cell;
        gHeapPos[cell] = static_cast<int16_t>(i);
        heapSiftUp(i);
    } else if (f < gHeapF[pos]) {
        gHeapF[pos] = f;
        heapSiftUp(pos);
    }
}

uint16_t heapPop() {
    uint16_t top = gHeapCell[0];
    gHeapPos[top] = -1;
    --gHeapSize;
    if (gHeapSize > 0) {
        gHeapF[0]           = gHeapF[gHeapSize];
        gHeapCell[0]        = gHeapCell[gHeapSize];
        gHeapPos[gHeapCell[0]] = 0;
        heapSiftDown(0);
    }
    return top;
}

int runAstar(int strictLevel) {
    int sx = clampi(static_cast<int>(floorf(gX / cfg::S1_GRID_RES_M)), 0, kNX - 1);
    int sy = clampi(static_cast<int>(floorf(gY / cfg::S1_GRID_RES_M)), 0, kNY - 1);
    uint16_t sidx = static_cast<uint16_t>(sy * kNX + sx);

    constexpr float kInf = 1e18f;
    for (int i = 0; i < kN; ++i) {
        gCost[i]    = kInf;
        gParent[i]  = -1;
        gClosed[i]  = 0;
        gHeapPos[i] = -1;
    }
    gHeapSize = 0;
    gCost[sidx] = 0.0f;
    heapPushOrDecrease(sidx, 0.0f);

    static constexpr int8_t kDx[8]   = { 1, -1,  0,  0,  1,  1, -1, -1};
    static constexpr int8_t kDy[8]   = { 0,  0,  1, -1,  1, -1,  1, -1};
    static constexpr float  kStep[8] = {
        cfg::S1_GRID_RES_M, cfg::S1_GRID_RES_M, cfg::S1_GRID_RES_M, cfg::S1_GRID_RES_M,
        cfg::S1_GRID_RES_M * 1.4142135f, cfg::S1_GRID_RES_M * 1.4142135f,
        cfg::S1_GRID_RES_M * 1.4142135f, cfg::S1_GRID_RES_M * 1.4142135f
    };

    int found = -1;
    while (gHeapSize > 0) {
        uint16_t c = heapPop();
        if (gClosed[c] != 0) {
            continue;
        }
        gClosed[c] = 1;
        if (gGoal[c] != 0) {
            found = c;
            break;
        }
        int cx = c % kNX;
        int cy = c / kNX;
        float gc = gCost[c];

        for (int dir = 0; dir < 8; ++dir) {
            int nx = cx + kDx[dir];
            int ny = cy + kDy[dir];
            if (nx < 0 || ny < 0 || nx >= kNX || ny >= kNY) {
                continue;
            }
            int n = ny * kNX + nx;
            if (gClosed[n] != 0) {
                continue;
            }
            if (isCellBlocked(n, strictLevel, sx, sy)) {
                continue;
            }
            if (kDx[dir] != 0 && kDy[dir] != 0 &&
                (gOcc[cy * kNX + nx] != 0 || gOcc[ny * kNX + cx] != 0)) {
                continue;
            }

            float ng = gc + kStep[dir] * (1.0f + cfg::S1_SOFT_W * static_cast<float>(gSoft[n]) * 0.01f);
            if (ng < gCost[n]) {
                gCost[n]   = ng;
                gParent[n] = static_cast<int16_t>(c);
                float h = cfg::S1_GRID_RES_M * hypotf(static_cast<float>(nx) - gGoalCx,
                                                      static_cast<float>(ny) - gGoalCy);
                heapPushOrDecrease(static_cast<uint16_t>(n), ng + h);
            }
        }
    }

    if (found < 0) {
        return 0;
    }

    int len = 0;
    int cur = found;
    while (cur >= 0 && len < kMaxPathCells) {
        gRawCells[len++] = static_cast<uint16_t>(cur);
        cur = gParent[cur];
    }
    // Reverse in-place
    for (int i = 0; i < len / 2; ++i) {
        uint16_t tmp = gRawCells[i];
        gRawCells[i] = gRawCells[len - 1 - i];
        gRawCells[len - 1 - i] = tmp;
    }
    return len;
}

bool lineOfSightOk(uint16_t a, uint16_t b, int strictLevel, int sx, int sy, uint16_t softLim) {
    int x0 = a % kNX, y0 = a / kNX;
    int x1 = b % kNX, y1 = b / kNX;
    int dx = abs(x1 - x0);
    int dy = abs(y1 - y0);
    int stepX = (x0 < x1) ? 1 : -1;
    int stepY = (y0 < y1) ? 1 : -1;
    int err = dx - dy;

    while (true) {
        int idx = y0 * kNX + x0;
        if (isCellBlocked(idx, strictLevel, sx, sy) || gSoft[idx] > softLim) {
            return false;
        }
        if (x0 == x1 && y0 == y1) {
            break;
        }
        int e2 = err * 2;
        if (e2 > -dy) { err -= dy; x0 += stepX; }
        if (e2 <  dx) { err += dx; y0 += stepY; }
    }
    return true;
}

bool replan(uint32_t now) {
    int rawLen = 0;
    int usedStrict = 2;
    for (int s = 2; s >= 0; --s) {
        rawLen = runAstar(s);
        if (rawLen > 0) {
            usedStrict = s;
            break;
        }
    }
    gLastReplanMs = now;
    ++gReplanCount;

    if (rawLen == 0) {
        gWpCount = 0;
        gWpSeg   = 0;
        return false;
    }

    int sx = clampi(static_cast<int>(floorf(gX / cfg::S1_GRID_RES_M)), 0, kNX - 1);
    int sy = clampi(static_cast<int>(floorf(gY / cfg::S1_GRID_RES_M)), 0, kNY - 1);

    // Smooth path with line-of-sight pruning
    int smCount = 0;
    gSmoothCells[smCount++] = gRawCells[0];
    int i = 0;
    while (i < rawLen - 1 && smCount < kMaxWaypoints) {
        int best = i + 1;
        uint16_t maxSoft = (gSoft[gRawCells[i]] > gSoft[gRawCells[i + 1]])
                               ? gSoft[gRawCells[i]] : gSoft[gRawCells[i + 1]];
        int j = i + 2;
        while (j < rawLen) {
            if (gSoft[gRawCells[j - 1]] > maxSoft) maxSoft = gSoft[gRawCells[j - 1]];
            if (gSoft[gRawCells[j]] > maxSoft)     maxSoft = gSoft[gRawCells[j]];
            uint16_t lim = (maxSoft > 25U) ? maxSoft : 25U;
            if (!lineOfSightOk(gRawCells[i], gRawCells[j], usedStrict, sx, sy, lim)) {
                break;
            }
            best = j;
            ++j;
        }
        gSmoothCells[smCount++] = gRawCells[best];
        i = best;
    }

    gWpCount = 0;
    gWpX[gWpCount] = gX;
    gWpY[gWpCount] = gY;
    ++gWpCount;
    for (int k = 1; k < smCount && gWpCount < kMaxWaypoints; ++k) {
        uint16_t c = gSmoothCells[k];
        gWpX[gWpCount] = (static_cast<float>(c % kNX) + 0.5f) * cfg::S1_GRID_RES_M;
        gWpY[gWpCount] = (static_cast<float>(c / kNX) + 0.5f) * cfg::S1_GRID_RES_M;
        ++gWpCount;
    }
    if (gWpCount < 2) {
        gWpX[1] = cfg::S1_GATE_CX_M;
        gWpY[1] = 1.00f;
        gWpCount = 2;
    }
    gWpSeg = 0;

    Console.printf("[S1] PLAN #%u: strict=%d raw=%d wp=%d from (%.2f,%.2f)\r\n",
                  gReplanCount, usedStrict, rawLen, gWpCount, gX, gY);
    return true;
}

bool isUpcomingPathBlocked() {
    if (gWpCount < 2) {
        return true;
    }
    int sx = clampi(static_cast<int>(floorf(gX / cfg::S1_GRID_RES_M)), 0, kNX - 1);
    int sy = clampi(static_cast<int>(floorf(gY / cfg::S1_GRID_RES_M)), 0, kNY - 1);

    int startSeg = (gWpSeg > 0) ? (gWpSeg - 1) : 0;
    for (int k = startSeg; k < gWpCount - 1; ++k) {
        int x0 = clampi(static_cast<int>(floorf(gWpX[k]     / cfg::S1_GRID_RES_M)), 0, kNX - 1);
        int y0 = clampi(static_cast<int>(floorf(gWpY[k]     / cfg::S1_GRID_RES_M)), 0, kNY - 1);
        int x1 = clampi(static_cast<int>(floorf(gWpX[k + 1] / cfg::S1_GRID_RES_M)), 0, kNX - 1);
        int y1 = clampi(static_cast<int>(floorf(gWpY[k + 1] / cfg::S1_GRID_RES_M)), 0, kNY - 1);
        int dx = abs(x1 - x0), dy = abs(y1 - y0);
        int stepX = (x0 < x1) ? 1 : -1;
        int stepY = (y0 < y1) ? 1 : -1;
        int err = dx - dy;
        while (true) {
            int idx = y0 * kNX + x0;
            if (isCellBlocked(idx, 2, sx, sy)) {
                return true;
            }
            if (x0 == x1 && y0 == y1) break;
            int e2 = err * 2;
            if (e2 > -dy) { err -= dy; x0 += stepX; }
            if (e2 <  dx) { err += dx; y0 += stepY; }
        }
    }
    return false;
}

// ============================================================================
// Pure Pursuit, Reactive Safety & State Helpers
// ============================================================================
void getLookahead(float& tx, float& ty) {
    while (gWpSeg < gWpCount - 2) {
        float ax = gWpX[gWpSeg],     ay = gWpY[gWpSeg];
        float bx = gWpX[gWpSeg + 1], by = gWpY[gWpSeg + 1];
        float vx = bx - ax, vy = by - ay;
        float ll = vx * vx + vy * vy;
        float tproj = (ll > 1e-6f) ? (((gX - ax) * vx + (gY - ay) * vy) / ll) : 1.0f;
        if (tproj >= 1.0f || hypotf(bx - gX, by - gY) < cfg::S1_LOOKAHEAD_M * 0.6f) {
            ++gWpSeg;
        } else {
            break;
        }
    }

    float ax = gWpX[gWpSeg],     ay = gWpY[gWpSeg];
    float bx = gWpX[gWpSeg + 1], by = gWpY[gWpSeg + 1];
    float vx = bx - ax, vy = by - ay;
    float ll = vx * vx + vy * vy;
    float tproj = (ll > 1e-6f) ? clampf(((gX - ax) * vx + (gY - ay) * vy) / ll, 0.0f, 1.0f) : 1.0f;
    float px = ax + vx * tproj;
    float py = ay + vy * tproj;

    float rem = cfg::S1_LOOKAHEAD_M;
    int i = gWpSeg;
    while (i + 1 < gWpCount) {
        float nx = gWpX[i + 1], ny = gWpY[i + 1];
        float d = hypotf(nx - px, ny - py);
        if (d >= rem) {
            if (d < 1e-6f) {
                tx = nx; ty = ny;
                return;
            }
            float f = rem / d;
            tx = px + (nx - px) * f;
            ty = py + (ny - py) * f;
            return;
        }
        rem -= d;
        px = nx; py = ny;
        ++i;
    }
    tx = gWpX[gWpCount - 1];
    ty = gWpY[gWpCount - 1];
}

void applyReactiveSafety(float& vU, float& wU) {
    float df  = static_cast<float>(gTof[0].value) * 0.001f;
    float dlf = static_cast<float>(gTof[1].value) * 0.001f;
    float drf = static_cast<float>(gTof[2].value) * 0.001f;
    float dl  = static_cast<float>(gTof[3].value) * 0.001f;
    float dr  = static_cast<float>(gTof[4].value) * 0.001f;

    if (vU > 0.0f) {
        if (df < 0.24f) {
            float scale = clampf((df - 0.09f) / 0.15f, 0.0f, 1.0f);
            vU *= (0.25f + 0.75f * scale);
        }
        if (df < 0.105f) {
            vU = 0.0f;
            wU = (dlf + dl > drf + dr) ? cfg::S1_TURN_U : -cfg::S1_TURN_U;
            return;
        }
    }

    // Gentle side/diagonal repulsion (positive wU turns left)
    if (dlf < 0.14f) wU -= 2.2f * (0.14f - dlf);
    if (drf < 0.14f) wU += 2.2f * (0.14f - drf);
    if (dl  < 0.11f) wU -= 2.5f * (0.11f - dl);
    if (dr  < 0.11f) wU += 2.5f * (0.11f - dr);
    wU = clampf(wU, -cfg::S1_W_MAX_U, cfg::S1_W_MAX_U);
}

bool inGoalBox() {
    return (fabsf(gX - cfg::S1_GATE_CX_M) < 0.085f) && (gY > 0.94f) && (gY < 1.16f);
}

void startScan(bool forget, uint32_t now) {
    if (forget) {
        forgetDynamicObstacles();
    }
    gScanAcc    = 0.0f;
    gScanPrevTh = gTh;
    gScanT0     = now;
    gState      = St::SCAN;
    Console.printf("[S1] -> SCAN (forget=%d)\r\n", forget ? 1 : 0);
}

void startReverse(uint32_t durMs, bool thenScan, uint32_t now) {
    gRevT0       = now;
    gRevDurMs    = durMs;
    gRevThenScan = thenScan;
    gTgtL        = -cfg::S1_REVERSE_PWM;
    gTgtR        = -cfg::S1_REVERSE_PWM;
    gState       = St::REVERSE;
    Console.printf("[S1] -> REVERSE (%lu ms, F0=%d)\r\n",
                  static_cast<unsigned long>(durMs), gTof[0].value);
}

void resetProgress(uint32_t now) {
    gProgRefX  = gX;
    gProgRefY  = gY;
    gProgRefTh = gTh;
    gProgT0    = now;
}

void pollAllTof() {
    for (uint8_t i = 0; i < TOF_COUNT; ++i) {
        if (!hal::sensors::tof::present(i)) {
            gTof[i].value = cfg::S1_TOF_MAX_MM;
            continue;
        }
        int16_t mm = 0;
        if (!hal::sensors::tof::poll(i, mm)) {
            continue;
        }
        if (mm <= 0) {
            continue;
        }
        gTof[i].push((mm > cfg::S1_TOF_MAX_MM) ? cfg::S1_TOF_MAX_MM : mm);
    }
}

void pollFloorColor() {
    ++gColorTickDiv;
    if (gColorTickDiv < 5U) {  // ~10 Hz
        return;
    }
    gColorTickDiv = 0;
    if (!hal::sensors::color::present()) {
        gLastFloor = "?";
        return;
    }
    uint16_t c = 0, r = 0, g = 0, b = 0;
    if (hal::sensors::color::read(c, r, g, b)) {
        gLastFloor = hal::sensors::color::classify(c, r, g, b);
    }
}

void formatTofField(uint8_t idx, char out[8]) {
    if (!hal::sensors::tof::present(idx)) {
        snprintf(out, 8, "--");
    } else {
        snprintf(out, 8, "%d", gTof[idx].value);
    }
}

void printStatusLog() {
    char sF0[8], sFL[8], sFR[8], sL[8], sR[8];
    formatTofField(0, sF0);
    formatTofField(1, sFL);
    formatTofField(2, sFR);
    formatTofField(3, sL);
    formatTofField(4, sR);

    Console.printf("S1 %-7s | XY(%4.2f,%4.2f) TH%+6.1f | F0 %4s FL %4s FR %4s L %4s R %4s | FLR %-5s | PWM %+4d/%+4d | WP %d/%d\r\n",
                  stateName(),
                  gX, gY, gTh * kRad2Deg,
                  sF0, sFL, sFR, sL, sR,
                  gLastFloor,
                  static_cast<int>(lroundf(gAppL)),
                  static_cast<int>(lroundf(gAppR)),
                  gWpSeg, gWpCount);
}

void updateBattery(uint32_t now) {
    if (now - gLastBattCheckMs < cfg::S1_BATT_CHECK_MS) {
        return;
    }
    gLastBattCheckMs = now;
    gVbat = hal::ui::battVolts();

    if (gVbat > cfg::S1_BATT_PRESENT_V && gVbat < cfg::BATT_LOW_V) {
        bool periodElapsed = !gBattWarnedOnce || (now - gLastBattWarnMs >= cfg::S1_BATT_WARN_PERIOD_MS);
        if (periodElapsed && !hal::ui::buzzerBusy()) {
            gBattWarnedOnce = true;
            gLastBattWarnMs = now;
            hal::ui::beep(400, 200, 3);
            Console.printf("[S1] LOW BATTERY %.2f V\r\n", gVbat);
        }
    }
}

bool isDriveState(St s) {
    return s == St::PLAN || s == St::FOLLOW || s == St::SCAN ||
           s == St::REVERSE || s == St::ALIGN || s == St::GATE;
}

}  // namespace

void begin() {
    initTables();
    buildStaticMap();
    for (uint8_t i = 0; i < TOF_COUNT; ++i) {
        gTof[i].reset();
    }
    gState           = St::IDLE;
    gCompleted       = false;
    gTgtL = gTgtR    = 0.0f;
    gAppL = gAppR    = 0.0f;
    gX               = cfg::S1_START_X_M;
    gY               = cfg::S1_START_Y_M;
    gTh              = cfg::S1_START_TH_RAD;
    gWpCount         = 0;
    gWpSeg           = 0;
    gVbat            = hal::ui::battVolts();
    gLastBattCheckMs = millis();
    gBattWarnedOnce  = false;

    hal::ui::setLed(MCP_BIT_LED_GREEN, false);
    hal::ui::setLed(MCP_BIT_LED_BLUE,  false);
    (void)hal::ui::takePressEdge(MCP_BIT_START);

    Console.printf("[S1] ready (A* Grid + Pure Pursuit): START button or 'run1'\r\n");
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
        case St::IDLE:    return "IDLE";
        case St::CALIB:   return "CALIB";
        case St::ARMED:   return "ARMED";
        case St::PLAN:    return "PLAN";
        case St::FOLLOW:  return "FOLLOW";
        case St::SCAN:    return "SCAN";
        case St::REVERSE: return "REVERSE";
        case St::ALIGN:   return "ALIGN";
        case St::GATE:    return "GATE";
        default:          return "?";
    }
}

void requestStart() {
    if (gState != St::IDLE) {
        return;
    }

    // Always re-verify and wake IMU before arming
    if (!hal::sensors::imu::begin()) {
        delay(20);
        (void)hal::sensors::imu::begin();
    }
    if (hal::sensors::tof::countPresent() < TOF_COUNT) {
        (void)hal::sensors::tof::begin();
        (void)hal::sensors::color::begin();
    }

    if (!hal::sensors::imu::present() || !hal::sensors::tof::present(0)) {
        Console.printf("[S1] REFUSED: IMU/F0 missing\r\n");
        hal::ui::beep(600, 0, 1);
        hal::ui::setRgb(50, 0, 0);
        return;
    }

    Console.printf("[S1] START: hold still, zeroing gyro...\r\n");
    hal::ui::setLed(MCP_BIT_LED_BLUE,  false);
    hal::ui::setLed(MCP_BIT_LED_GREEN, false);
    hal::ui::setRgb(50, 40, 0);  // Yellow = calibrating
    gCompleted = false;

    buildStaticMap();
    for (uint8_t i = 0; i < TOF_COUNT; ++i) {
        gTof[i].reset();
    }
    gTgtL = gTgtR  = 0.0f;
    gAppL = gAppR  = 0.0f;
    gX             = cfg::S1_START_X_M;
    gY             = cfg::S1_START_Y_M;
    gTh            = cfg::S1_START_TH_RAD;
    gOdomInit      = false;
    gTurning       = false;
    gWpCount       = 0;
    gWpSeg         = 0;
    gReplanCount   = 0;
    gPlanFail      = 0;
    gStuckCount    = 0;
    gAlignStable   = 0;
    gGateColorHits = 0;
    gColorTickDiv  = 0;
    gLastFloor     = "?";

    uint32_t now = millis();
    gCalSumZ    = 0;
    gCalCount   = 0;
    gCalStartMs = now;
    gLastTickMs = now;
    gLastLogMs  = now;
    gState      = St::CALIB;
}

void requestStop(const char* why) {
    hal::drive::stop();
    gTgtL = gTgtR = 0.0f;
    gAppL = gAppR = 0.0f;
    hal::ui::setLed(MCP_BIT_LED_GREEN, false);
    hal::ui::setLed(MCP_BIT_LED_BLUE,  true);
    hal::ui::setRgb(50, 0, 0);  // Red = stopped
    Console.printf("[S1] STOP (%s) -> IDLE | XY=(%.2f,%.2f) TH=%.1f\r\n",
                  (why != nullptr) ? why : "stop", gX, gY, gTh * kRad2Deg);
    gState = St::IDLE;
}

void printMap() {
    Console.printf("\r\n=== S1 Occupancy Grid (2.44x1.22m, downsampled 2x; #=occ .=free *=path R=robot G=gate) ===\r\n");
    int rx = clampi(static_cast<int>(floorf(gX / cfg::S1_GRID_RES_M)), 0, kNX - 1) / 2;
    int ry = clampi(static_cast<int>(floorf(gY / cfg::S1_GRID_RES_M)), 0, kNY - 1) / 2;

    // Print top (y=1.22, gate side) down to bottom (y=0, start side)
    for (int py = (kNY - 1) / 2; py >= 0; --py) {
        char row[64];
        int cols = (kNX + 1) / 2;
        for (int px = 0; px < cols; ++px) {
            char ch = '.';
            bool anyOcc = false, anyGoal = false;
            for (int dy = 0; dy < 2; ++dy) {
                for (int dx = 0; dx < 2; ++dx) {
                    int ix = px * 2 + dx;
                    int iy = py * 2 + dy;
                    if (ix < kNX && iy < kNY) {
                        int idx = iy * kNX + ix;
                        if (gOcc[idx] != 0) anyOcc = true;
                        if (gGoal[idx] != 0) anyGoal = true;
                    }
                }
            }
            if (anyOcc) ch = '#';
            else if (anyGoal) ch = 'G';

            for (int w = 0; w < gWpCount; ++w) {
                int wx = clampi(static_cast<int>(floorf(gWpX[w] / cfg::S1_GRID_RES_M)), 0, kNX - 1) / 2;
                int wy = clampi(static_cast<int>(floorf(gWpY[w] / cfg::S1_GRID_RES_M)), 0, kNY - 1) / 2;
                if (wx == px && wy == py && ch != '#') {
                    ch = '*';
                    break;
                }
            }
            if (px == rx && py == ry) ch = 'R';
            row[px] = ch;
        }
        row[cols] = '\0';
        Console.printf("%s\r\n", row);
    }
    Console.printf("Pose: XY=(%.2f, %.2f) TH=%.1f deg | Replans=%u\r\n",
                  gX, gY, gTh * kRad2Deg, gReplanCount);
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

    // 2. Periodic battery check (START button is managed centrally by comp::tick)
    updateBattery(now);

    // 4. IDLE
    if (gState == St::IDLE) {
        return;
    }

    // 5. CALIB: 500 ms non-blocking gyro-Z bias zeroing
    if (gState == St::CALIB) {
        int16_t a[3] = {};
        int16_t g[3] = {};
        if (hal::sensors::imu::readRaw(a, g, nullptr)) {
            gCalSumZ += g[2];
            ++gCalCount;
        }
        if (now - gCalStartMs >= cfg::S1_GYRO_ZERO_MS) {
            if (gCalCount < 30U) {
                Console.printf("[S1] CALIB got only %lu samples\r\n", static_cast<unsigned long>(gCalCount));
                requestStop("imu read fail");
                return;
            }
            float meanZ = static_cast<float>(gCalSumZ) / static_cast<float>(gCalCount);
            hal::sensors::imu::setGyroBiasZ(meanZ);
            hal::sensors::imu::resetYaw();
            hal::ui::beep(80, 120, 2);
            hal::ui::setLed(MCP_BIT_LED_GREEN, true);
            hal::ui::setRgb(0, 50, 0);  // Green = armed & running
            gArmT0      = now;
            gLastTickMs = now;
            gState      = St::ARMED;
            Console.printf("[S1] ARMED: hands clear (1.5 s) [biasZ=%.2f, n=%lu]\r\n",
                          meanZ, static_cast<unsigned long>(gCalCount));
        }
        if (now - gLastLogMs >= cfg::S1_LOG_MS) {
            gLastLogMs = now;
            printStatusLog();
        }
        return;
    }

    // 6. Control tick (50 Hz)
    if (now - gLastTickMs < cfg::S1_LOOP_MS) {
        return;
    }
    float dt = clampf(static_cast<float>(now - gLastTickMs) / 1000.0f, 0.001f, 0.1f);
    gLastTickMs = now;

    pollAllTof();
    pollFloorColor();
    float yawDeg = hal::sensors::imu::updateYaw();

    if (isDriveState(gState) && (now - gRunT0 > cfg::S1_MAX_RUN_MS)) {
        requestStop("max run time");
        return;
    }

    // 7. ARMED: wait 1.5 s hand clearance, snap initial Y from left (-Y) wall if visible
    if (gState == St::ARMED) {
        if (now - gArmT0 >= cfg::S1_HAND_CLEAR_MS) {
            hal::sensors::imu::resetYaw();
            gX        = cfg::S1_START_X_M;
            gY        = cfg::S1_START_Y_M;
            gTh       = cfg::S1_START_TH_RAD;
            gOdomInit = false;

            // Facing -X in bottom-right start square: L+90 points straight at -Y bottom wall
            if (hal::sensors::tof::present(3) && gTof[3].value >= 15 && gTof[3].value < 220) {
                float yEst = cfg::S1_WALL_IN_M + cfg::S1_SENS_L_Y_M + static_cast<float>(gTof[3].value) * 0.001f;
                if (yEst >= 0.08f && yEst <= 0.24f) {
                    gY = yEst;
                }
            }

            updateOdometry(0.0f);
            mapUpdate();
            gRunT0        = now;
            gLastReplanMs = now - 1000UL;
            resetProgress(now);
            gState        = St::PLAN;
            Console.printf("[S1] GO! Start pose=(%.2f, %.2f) -> Gate=(%.2f, %.2f)\r\n",
                          gX, gY, cfg::S1_GATE_CX_M, cfg::S1_FIELD_H_M);
        }
        if (now - gLastLogMs >= cfg::S1_LOG_MS) {
            gLastLogMs = now;
            printStatusLog();
        }
        return;
    }

    // 8. Live odometry, boundary wall-snap, and occupancy map update
    updateOdometry(yawDeg);
    wallCorrect();
    mapUpdate();

    // 9. Section 1 -> Section 2 transition detection (RED/DARK corridor or y > 1.35 m)
    bool nearGate = (gY > 1.05f) && (fabsf(gX - cfg::S1_GATE_CX_M) < 0.22f);
    if (nearGate && (strcmp(gLastFloor, "red") == 0 || strcmp(gLastFloor, "dark") == 0)) {
        ++gGateColorHits;
    } else {
        gGateColorHits = 0;
    }
    bool wallsClose = (gTof[3].value < 240) && (gTof[4].value < 240);
    if ((gState == St::GATE && gGateColorHits >= 3U && wallsClose) || (gY > 1.35f)) {
        hal::drive::stop();
        gTgtL = gTgtR = gAppL = gAppR = 0.0f;
        hal::ui::setLed(MCP_BIT_LED_GREEN, true);
        hal::ui::setLed(MCP_BIT_LED_BLUE,  false);
        hal::ui::setRgb(0, 50, 0);
        hal::ui::beep(100, 100, 3);
        Console.printf("[S1] COMPLETE! Section 2 Maze entrance reached at XY=(%.2f,%.2f) FLR=%s t=%.1fs\r\n",
                      gX, gY, gLastFloor, static_cast<float>(now - gRunT0) * 0.001f);
        gCompleted = true;
        gState     = St::IDLE;
        return;
    }

    // 10. State machine execution
    float vU = 0.0f;
    float wU = 0.0f;
    bool useVW = true;

    if (gState == St::PLAN) {
        if (replan(now)) {
            gPlanFail = 0;
            resetProgress(now);
            gState = St::FOLLOW;
        } else {
            ++gPlanFail;
            startScan(gPlanFail >= 2U, now);
        }
        vU = 0.0f;
        wU = 0.0f;
    } else if (gState == St::FOLLOW) {
        if (inGoalBox()) {
            gAlignStable = 0;
            gState = St::ALIGN;
            Console.printf("[S1] FOLLOW -> ALIGN (goal box reached at %.2f, %.2f)\r\n", gX, gY);
        } else if (static_cast<float>(gTof[0].value) * 0.001f < cfg::S1_TOO_CLOSE_M) {
            startReverse(cfg::S1_REVERSE_MS, false, now);
            useVW = false;
        } else {
            // Check if current path is blocked or robot drifted into hard zone
            int rx = clampi(static_cast<int>(floorf(gX / cfg::S1_GRID_RES_M)), 0, kNX - 1);
            int ry = clampi(static_cast<int>(floorf(gY / cfg::S1_GRID_RES_M)), 0, kNY - 1);
            bool inHard = (gHard[ry * kNX + rx] != 0) && (now - gLastReplanMs > 600UL);
            if (gWpCount < 2 || inHard || isUpcomingPathBlocked()) {
                if (now - gLastReplanMs > 250UL || gWpCount < 2) {
                    if (!replan(now)) {
                        ++gPlanFail;
                        startScan(gPlanFail >= 2U, now);
                    } else {
                        gPlanFail = 0;
                    }
                }
            }

            // Progress / stuck watchdog
            if (hypotf(gX - gProgRefX, gY - gProgRefY) > cfg::S1_STUCK_DIST_M ||
                fabsf(wrapPi(gTh - gProgRefTh)) > cfg::S1_STUCK_YAW_RAD) {
                resetProgress(now);
            } else if (now - gProgT0 > cfg::S1_STUCK_MS) {
                ++gStuckCount;
                resetProgress(now);
                Console.printf("[S1] STUCK #%u -> reverse & %s\r\n",
                              gStuckCount, (gStuckCount % 2U == 0) ? "forget+scan" : "replan");
                startReverse(cfg::S1_REVERSE_MS + 100UL, true, now);
                useVW = false;
            }

            if (gState == St::FOLLOW && gWpCount >= 2) {
                float tx = cfg::S1_GATE_CX_M, ty = 1.00f;
                getLookahead(tx, ty);
                float err = wrapPi(atan2f(ty - gY, tx - gX) - gTh);

                if (gTurning) {
                    if (fabsf(err) < cfg::S1_TURN_OUT_RAD) gTurning = false;
                } else if (fabsf(err) > cfg::S1_TURN_IN_RAD) {
                    gTurning = true;
                }

                if (gTurning) {
                    vU = 0.0f;
                    float mag = clampf(cfg::S1_KP_W * fabsf(err), cfg::S1_TURN_U * 0.75f, cfg::S1_W_MAX_U);
                    wU = (err >= 0.0f) ? mag : -mag;
                } else {
                    float cosE = fmaxf(0.0f, cosf(err));
                    vU = cfg::S1_CRUISE_U * cosE * cosE;
                    if (vU < 0.12f) vU = 0.12f;
                    wU = clampf(cfg::S1_KP_W * err, -cfg::S1_W_MAX_U, cfg::S1_W_MAX_U);
                }
                applyReactiveSafety(vU, wU);
            }
        }
    } else if (gState == St::SCAN) {
        gScanAcc += fabsf(wrapPi(gTh - gScanPrevTh));
        gScanPrevTh = gTh;
        if (gScanAcc >= kTwoPi || (now - gScanT0 > cfg::S1_SCAN_TIMEOUT_MS)) {
            gWpCount = 0;
            resetProgress(now);
            gState = St::PLAN;
            vU = 0.0f;
            wU = 0.0f;
            Console.printf("[S1] SCAN done (%.0f deg) -> PLAN\r\n", gScanAcc * kRad2Deg);
        } else {
            vU = 0.0f;
            wU = cfg::S1_TURN_U;
        }
    } else if (gState == St::REVERSE) {
        useVW = false;
        gTgtL = -cfg::S1_REVERSE_PWM;
        gTgtR = -cfg::S1_REVERSE_PWM;
        if (now - gRevT0 >= gRevDurMs) {
            if (gRevThenScan) {
                startScan((gStuckCount % 2U) == 0, now);
            } else {
                gState = St::PLAN;
            }
        }
    } else if (gState == St::ALIGN) {
        float err = wrapPi(cfg::S1_NORTH_YAW_RAD - gTh);
        if (fabsf(err) < 0.07f) {
            ++gAlignStable;
            vU = 0.0f;
            wU = 0.0f;
            if (gAlignStable >= 3U) {
                gState = St::GATE;
                Console.printf("[S1] ALIGN -> GATE (entering Section 2 corridor)\r\n");
            }
        } else {
            gAlignStable = 0;
            vU = 0.0f;
            float mag = clampf(cfg::S1_KP_W * fabsf(err), cfg::S1_TURN_U * 0.70f, cfg::S1_W_MAX_U);
            wU = (err >= 0.0f) ? mag : -mag;
        }
    } else if (gState == St::GATE) {
        // Center between left & right transition walls while heading North (+pi/2)
        float dl = static_cast<float>(gTof[3].value) * 0.001f;
        float dr = static_cast<float>(gTof[4].value) * 0.001f;
        float lat = 0.0f;
        if (gTof[3].value < 260 && gTof[4].value < 260) {
            lat = -(dr - dl) * 0.5f;  // +ve = displaced east (+x)
        } else {
            lat = gX - cfg::S1_GATE_CX_M;
        }
        float tgtTh = cfg::S1_NORTH_YAW_RAD + clampf(3.0f * lat, -0.25f, 0.25f);
        float err   = wrapPi(tgtTh - gTh);
        vU = (gTof[0].value < 90) ? 0.0f : cfg::S1_GATE_U;
        wU = clampf(cfg::S1_KP_W * err, -0.45f, 0.45f);
    }

    if (useVW) {
        setDriveTargetsVW(vU, wU);
    }

    // 11. Smooth PWM ramp & motor output
    if (isDriveState(gState)) {
        float maxStep = cfg::S1_RAMP_PWM_PER_S * dt;
        gAppL = rampToward(gAppL, gTgtL, maxStep);
        gAppR = rampToward(gAppR, gTgtR, maxStep);
        hal::drive::setMotors(toDuty(gAppL), toDuty(gAppR), cfg::S1_MOTOR_WATCHDOG_MS);
    }

    // 12. 5 Hz diagnostic log
    if (now - gLastLogMs >= cfg::S1_LOG_MS) {
        gLastLogMs = now;
        printStatusLog();
    }
}

}  // namespace section1
