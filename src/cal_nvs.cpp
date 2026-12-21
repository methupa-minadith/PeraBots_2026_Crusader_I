#include "cal_nvs.h"

#include <Arduino.h>
#include "wifi_serial.h"
#include <Preferences.h>

#include "hal_sensors.h"
#include "hal_ui.h"
#include "robot_settings.h"

namespace cal {

namespace {

inline constexpr const char* kNvsNamespace = "crusader";

Preferences gPrefs;
float       gWhiteR = cfg::COLOR_WHITE_R;
float       gWhiteG = cfg::COLOR_WHITE_G;
float       gWhiteB = cfg::COLOR_WHITE_B;
uint16_t    gLineMin[LINE_COUNT];
uint16_t    gLineMax[LINE_COUNT];
MazeClues   gClues;

uint16_t defaultLineMin(uint8_t ch) {
    if (cfg::LINE_USE_RC_MODE) return cfg::LINE_RC_WHITE_US;
    return (ch < LINE_COUNT) ? cfg::LINE_CH_MIN[ch] : cfg::LINE_RAW_MIN;
}

uint16_t defaultLineMax(uint8_t ch) {
    if (cfg::LINE_USE_RC_MODE) return cfg::LINE_RC_BLACK_US;
    return (ch < LINE_COUNT) ? cfg::LINE_CH_MAX[ch] : cfg::LINE_RAW_MAX;
}

inline constexpr uint8_t kLineCalVersion = 2;

void loadDefaults() {
    gWhiteR = cfg::COLOR_WHITE_R;
    gWhiteG = cfg::COLOR_WHITE_G;
    gWhiteB = cfg::COLOR_WHITE_B;
    for (uint8_t i = 0; i < LINE_COUNT; ++i) {
        gLineMin[i] = defaultLineMin(i);
        gLineMax[i] = defaultLineMax(i);
    }
    gClues = MazeClues{};
}

}  // namespace

void begin() {
    loadDefaults();
    if (!gPrefs.begin(kNvsNamespace, true)) {
        Console.printf("[CAL] NVS not initialized yet; using bench defaults.\r\n");
        return;
    }

    gWhiteR = gPrefs.getFloat("wR", cfg::COLOR_WHITE_R);
    gWhiteG = gPrefs.getFloat("wG", cfg::COLOR_WHITE_G);
    gWhiteB = gPrefs.getFloat("wB", cfg::COLOR_WHITE_B);
    if (gWhiteR < 50.0f) gWhiteR = cfg::COLOR_WHITE_R;
    if (gWhiteG < 50.0f) gWhiteG = cfg::COLOR_WHITE_G;
    if (gWhiteB < 50.0f) gWhiteB = cfg::COLOR_WHITE_B;

    if (gPrefs.isKey("gBiasZ")) {
        float bz = gPrefs.getFloat("gBiasZ", 0.0f);
        hal::sensors::imu::setGyroBiasZ(bz);
    }

    uint8_t lVer = gPrefs.getUChar("lVer", 0);
    for (uint8_t i = 0; i < LINE_COUNT; ++i) {
        if (lVer == kLineCalVersion) {
            char kMin[8], kMax[8];
            snprintf(kMin, sizeof(kMin), "lmin%u", i);
            snprintf(kMax, sizeof(kMax), "lmax%u", i);
            gLineMin[i] = gPrefs.getUShort(kMin, defaultLineMin(i));
            gLineMax[i] = gPrefs.getUShort(kMax, defaultLineMax(i));
        } else {
            gLineMin[i] = defaultLineMin(i);
            gLineMax[i] = defaultLineMax(i);
        }
    }

    gClues.valid      = gPrefs.getBool("cValid", false);
    gClues.blueTiles  = gPrefs.getUChar("cBlue",  0);
    gClues.greenTiles = gPrefs.getUChar("cGreen", 0);
    gClues.rightTurns = gPrefs.getUChar("cRight", 0);
    gClues.leftTurns  = gPrefs.getUChar("cLeft",  0);

    gPrefs.end();
    printStatus();
}

void runQuickCal() {
    Console.printf("[CAL] Starting quick arena calibration (keep robot still on WHITE floor)...\r\n");
    hal::ui::setRgb(50, 40, 0);  // Yellow = calibrating

    // 1. Calibrate gyro bias (500 ms)
    float bx = 0.0f, by = 0.0f, bz = 0.0f;
    bool imuOk = hal::sensors::imu::present() || hal::sensors::imu::begin();
    if (imuOk) {
        imuOk = hal::sensors::imu::calibrateGyroBias(&bx, &by, &bz);
    }

    // 2. Sample TCS34725 white floor reference (10 samples)
    bool colorOk = hal::sensors::color::present() || hal::sensors::color::begin();
    uint32_t sumR = 0, sumG = 0, sumB = 0;
    uint8_t goodColor = 0;
    if (colorOk) {
        for (uint8_t i = 0; i < 10; ++i) {
            uint16_t c = 0, r = 0, g = 0, b = 0;
            if (hal::sensors::color::read(c, r, g, b) && c >= 500) {
                sumR += r;
                sumG += g;
                sumB += b;
                ++goodColor;
            }
            delay(55);
        }
    }

    if (goodColor >= 5) {
        gWhiteR = static_cast<float>(sumR) / static_cast<float>(goodColor);
        gWhiteG = static_cast<float>(sumG) / static_cast<float>(goodColor);
        gWhiteB = static_cast<float>(sumB) / static_cast<float>(goodColor);
    }

    // 3. Persist to NVS flash
    if (gPrefs.begin(kNvsNamespace, false)) {
        if (imuOk) {
            gPrefs.putFloat("gBiasZ", bz);
        }
        if (goodColor >= 5) {
            gPrefs.putFloat("wR", gWhiteR);
            gPrefs.putFloat("wG", gWhiteG);
            gPrefs.putFloat("wB", gWhiteB);
        }
        gPrefs.end();
    }

    Console.printf("[CAL] Done! IMU=%s (biasZ=%.2f) | ColorWhite=%s (R=%.0f G=%.0f B=%.0f)\r\n",
                  imuOk ? "OK" : "SKIP", bz,
                  (goodColor >= 5) ? "SAVED" : "KEPT",
                  gWhiteR, gWhiteG, gWhiteB);

    hal::ui::setRgb(0, 50, 0);  // Brief green flash
    delay(400);
}

void calibrateLine(uint32_t durationMs) {
    Console.printf("[CAL] Line calibration (%lu ms): sweep sensor back & forth over WHITE floor + BLACK line!\r\n",
                   static_cast<unsigned long>(durationMs));
    hal::ui::setRgb(50, 40, 0);

    uint16_t lo[LINE_COUNT];
    uint16_t hi[LINE_COUNT];
    for (uint8_t i = 0; i < LINE_COUNT; ++i) {
        lo[i] = 65535U;
        hi[i] = 0U;
    }

    uint32_t t0 = millis();
    uint16_t raw[LINE_COUNT] = {};
    while (millis() - t0 < durationMs) {
        if (cfg::LINE_USE_RC_MODE) {
            hal::sensors::line::readRcUs(raw, cfg::LINE_RC_TIMEOUT_US);
        } else {
            hal::sensors::line::readRaw(raw);
        }
        for (uint8_t i = 0; i < LINE_COUNT; ++i) {
            if (raw[i] < lo[i]) lo[i] = raw[i];
            if (raw[i] > hi[i]) hi[i] = raw[i];
        }
        wifi_serial::update();
        delay(10);
    }

    uint8_t goodCh = 0;
    for (uint8_t i = 0; i < LINE_COUNT; ++i) {
        if (hi[i] > lo[i] + 200U) {
            gLineMin[i] = lo[i];
            gLineMax[i] = hi[i];
            ++goodCh;
        } else {
            // Stuck / uncalibrated channel -> set equal bounds so readState() cleanly masks it out
            gLineMin[i] = lo[i];
            gLineMax[i] = lo[i];
        }
    }

    if (goodCh >= 3U && gPrefs.begin(kNvsNamespace, false)) {
        gPrefs.putUChar("lVer", kLineCalVersion);
        for (uint8_t i = 0; i < LINE_COUNT; ++i) {
            char kMin[8], kMax[8];
            snprintf(kMin, sizeof(kMin), "lmin%u", i);
            snprintf(kMax, sizeof(kMax), "lmax%u", i);
            gPrefs.putUShort(kMin, gLineMin[i]);
            gPrefs.putUShort(kMax, gLineMax[i]);
        }
        gPrefs.end();
    }

    Console.printf("[CAL] Line done (%u/8 active channels%s):\r\n  MIN:",
                   goodCh, (goodCh >= 3U) ? ", SAVED to NVS" : ", NOT saved (too few active)");
    for (uint8_t i = 0; i < LINE_COUNT; ++i) Console.printf(" %4u", gLineMin[i]);
    Console.printf("\r\n  MAX:");
    for (uint8_t i = 0; i < LINE_COUNT; ++i) Console.printf(" %4u", gLineMax[i]);
    Console.printf("\r\n");

    if (goodCh < 3U) {
        // Restore estimated defaults if sweep saw no contrast
        for (uint8_t i = 0; i < LINE_COUNT; ++i) {
            gLineMin[i] = defaultLineMin(i);
            gLineMax[i] = defaultLineMax(i);
        }
        Console.printf("[CAL] Restored arena per-channel defaults.\r\n");
    }
    hal::ui::setRgb(0, 50, 0);
    delay(250);
}

void resetDefaults() {
    if (gPrefs.begin(kNvsNamespace, false)) {
        gPrefs.clear();
        gPrefs.end();
    }
    loadDefaults();
    Console.printf("[CAL] NVS cleared; restored compile-time bench defaults.\r\n");
}

void printStatus() {
    Console.printf("[CAL] WhiteRef=(R=%.0f G=%.0f B=%.0f) | Clues: %s (B=%u G=%u R=%u L=%u)\r\n",
                  gWhiteR, gWhiteG, gWhiteB,
                  gClues.valid ? "VALID" : "none",
                  gClues.blueTiles, gClues.greenTiles,
                  gClues.rightTurns, gClues.leftTurns);
}

float whiteR() { return gWhiteR; }
float whiteG() { return gWhiteG; }
float whiteB() { return gWhiteB; }

const MazeClues& clues() { return gClues; }

void saveClues(uint8_t blueTiles, uint8_t greenTiles, uint8_t rightTurns, uint8_t leftTurns) {
    gClues.blueTiles  = blueTiles;
    gClues.greenTiles = greenTiles;
    gClues.rightTurns = rightTurns;
    gClues.leftTurns  = leftTurns;
    gClues.valid      = true;

    if (gPrefs.begin(kNvsNamespace, false)) {
        gPrefs.putBool("cValid", true);
        gPrefs.putUChar("cBlue",  blueTiles);
        gPrefs.putUChar("cGreen", greenTiles);
        gPrefs.putUChar("cRight", rightTurns);
        gPrefs.putUChar("cLeft",  leftTurns);
        gPrefs.end();
    }
    Console.printf("[CAL] Saved S2 clues to NVS: B=%u (Cyl1) G=%u (Cube1) R=%u (Cyl2) L=%u (Cube2)\r\n",
                  blueTiles, greenTiles, rightTurns, leftTurns);
}

void clearClues() {
    gClues = MazeClues{};
    if (gPrefs.begin(kNvsNamespace, false)) {
        gPrefs.putBool("cValid", false);
        gPrefs.end();
    }
}

namespace {

// Magic Square viewed from S2 entrance side (Row 0 = entrance, Col 0 = robot's LEFT)
inline constexpr uint8_t kMagic[3][3] = {
    {6, 1, 8},
    {7, 5, 3},
    {2, 9, 4}
};

// Winning lines ordered by Rulebook p.14 preference: horizontal rows first, then diagonals, then columns
inline constexpr uint8_t kWinLines[8][3] = {
    {6, 1, 8}, {7, 5, 3}, {2, 9, 4},  // Horizontal rows (preferred!)
    {6, 5, 4}, {8, 5, 2},              // Diagonals
    {6, 7, 2}, {1, 5, 9}, {8, 3, 4}   // Vertical columns
};

bool cellToRC(uint8_t cellNum, int8_t& outR, int8_t& outC) {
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

}  // namespace

Section3Plan solveSection3(const MazeClues& c) {
    Section3Plan p{};
    if (!c.valid) {
        return p;
    }
    p.valid = true;

    if (c.blueTiles > c.greenTiles) {
        p.isBlueClan  = true;
        p.myPiece1    = c.blueTiles;   // Cyl 1
        p.myPiece2    = c.rightTurns;  // Cyl 2
        p.enemyPiece1 = c.greenTiles;  // Cube 1
        p.enemyPiece2 = c.leftTurns;   // Cube 2
    } else if (c.greenTiles > c.blueTiles) {
        p.isBlueClan  = false;
        p.myPiece1    = c.greenTiles;  // Cube 1
        p.myPiece2    = c.leftTurns;   // Cube 2
        p.enemyPiece1 = c.blueTiles;   // Cyl 1
        p.enemyPiece2 = c.rightTurns;  // Cyl 2
    } else {
        p.isTie = true;
        return p;
    }

    auto isEnemy = [&](uint8_t cell) -> bool {
        return (cell == p.enemyPiece1) || (cell == p.enemyPiece2);
    };

    if (p.myPiece1 >= 1 && p.myPiece1 <= 9 &&
        p.myPiece2 >= 1 && p.myPiece2 <= 9 &&
        p.myPiece1 != p.myPiece2) {
        for (int i = 0; i < 8; ++i) {
            uint8_t a = kWinLines[i][0];
            uint8_t b = kWinLines[i][1];
            uint8_t d = kWinLines[i][2];
            uint8_t third = 0;
            if ((a == p.myPiece1 && b == p.myPiece2) || (a == p.myPiece2 && b == p.myPiece1)) third = d;
            else if ((a == p.myPiece1 && d == p.myPiece2) || (a == p.myPiece2 && d == p.myPiece1)) third = b;
            else if ((b == p.myPiece1 && d == p.myPiece2) || (b == p.myPiece2 && d == p.myPiece1)) third = a;

            if (third != 0 && !isEnemy(third)) {
                p.winCell       = third;
                p.winHorizontal = (i < 3);
                (void)cellToRC(third, p.winRow, p.winCol);
                break;
            }
        }
    }
    return p;
}

void printSection3Plan(const MazeClues& c) {
    if (!c.valid) {
        Console.printf("[S3 PLAN] No valid Section 2 clues stored yet.\r\n");
        return;
    }
    Section3Plan p = solveSection3(c);

    Console.printf("\r\n---------- Section 3 Nine-Point Board Plan ----------\r\n");
    Console.printf("  Clues: Blue=%u (Cyl1) | Green=%u (Cube1) | Right=%u (Cyl2) | Left=%u (Cube2)\r\n",
                   c.blueTiles, c.greenTiles, c.rightTurns, c.leftTurns);
    if (p.isTie) {
        Console.printf("  Clan:  TIE (Blue == Green -> check tile colors!)\r\n");
    } else {
        Console.printf("  Clan:  %s -> Pick up %s\r\n",
                       p.isBlueClan ? "BLUE SENTINELS" : "GREEN KEEPERS",
                       p.isBlueClan ? "BLUE CYLINDER (right pickup)" : "GREEN CUBE (left pickup)");
        if (p.winCell != 0) {
            Console.printf("  WINNING MOVE: Cell #%u (row=%d, col=%d, %s)\r\n",
                           p.winCell, p.winRow, p.winCol,
                           p.winHorizontal ? "horizontal row" : "diag/col");
        } else {
            Console.printf("  WINNING MOVE: None direct from (#%u, #%u) -> inspect board\r\n",
                           p.myPiece1, p.myPiece2);
        }
    }

    // Print 3x3 Magic Square oriented with Exit row at TOP and Entrance row at BOTTOM (robot's view)
    Console.printf("  Board view (TOP = END zone, BOTTOM = Maze exit; B=BlueCyl G=GreenCube *=WIN):\r\n");
    for (int r = 2; r >= 0; --r) {
        Console.printf("    ");
        for (int col = 0; col < 3; ++col) {
            uint8_t num = kMagic[r][col];
            char tag = ' ';
            if (num == c.blueTiles || num == c.rightTurns) tag = 'B';
            if (num == c.greenTiles || num == c.leftTurns) tag = (tag == 'B') ? '!' : 'G';
            if (p.winCell != 0 && num == p.winCell)        tag = '*';
            Console.printf("[%u%c] ", num, tag);
        }
        Console.printf(r == 2 ? " <- Exit row (END)\r\n" : (r == 0 ? " <- Entrance row (S2)\r\n" : "\r\n"));
    }
    Console.printf("-----------------------------------------------------\r\n");
}

uint16_t lineMin(uint8_t ch) {
    return (ch < LINE_COUNT) ? gLineMin[ch] : defaultLineMin(ch);
}

uint16_t lineMax(uint8_t ch) {
    return (ch < LINE_COUNT) ? gLineMax[ch] : defaultLineMax(ch);
}

}  // namespace cal
