#pragma once

#include <cstdint>

#include "pins.h"

namespace cal {

struct MazeClues {
    uint8_t blueTiles  = 0;  // Cylinder 1 position on Nine-Point Board
    uint8_t greenTiles = 0;  // Cube 1 position on Nine-Point Board
    uint8_t rightTurns = 0;  // Cylinder 2 position on Nine-Point Board
    uint8_t leftTurns  = 0;  // Cube 2 position on Nine-Point Board
    bool    valid      = false;
};

void begin();           // Load saved calibration & clues from ESP32 NVS
void runQuickCal();     // Official CAL button routine: gyro bias + white color balance -> NVS
void calibrateLine(uint32_t durationMs = 5000);  // Sweep over white+black line -> save per-ch min/max to NVS
void resetDefaults();   // Reset NVS to compile-time bench defaults
void printStatus();

// White-balance reference for TCS34725
float whiteR();
float whiteG();
float whiteB();

// Persisted Section 2 maze clues (survive reboot/battery swap for Section 3 restart)
const MazeClues& clues();
void saveClues(uint8_t blueTiles, uint8_t greenTiles, uint8_t rightTurns, uint8_t leftTurns);
void clearClues();

// Decoded Section 3 Nine-Point Board solution (Magic Square: [6 1 8] / [7 5 3] / [2 9 4])
struct Section3Plan {
    bool    valid         = false;
    bool    isBlueClan    = false;  // true = Blue Sentinels (Cylinder), false = Green Keepers (Cube)
    bool    isTie         = false;
    uint8_t myPiece1      = 0;      // Existing friendly piece #1 (1..9)
    uint8_t myPiece2      = 0;      // Existing friendly piece #2 (1..9)
    uint8_t enemyPiece1   = 0;      // Existing enemy piece #1 (1..9)
    uint8_t enemyPiece2   = 0;      // Existing enemy piece #2 (1..9)
    uint8_t winCell       = 0;      // Target winning cell (1..9), 0 if no direct 3-in-a-row win
    int8_t  winRow        = -1;     // 0=entrance, 1=middle, 2=exit
    int8_t  winCol        = -1;     // 0=left, 1=center, 2=right (viewed from entrance)
    bool    winHorizontal = false;
};

Section3Plan solveSection3(const MazeClues& c);
void printSection3Plan(const MazeClues& c);

// Line array calibration bounds (populated during CAL or defaults)
uint16_t lineMin(uint8_t ch);
uint16_t lineMax(uint8_t ch);

}  // namespace cal
