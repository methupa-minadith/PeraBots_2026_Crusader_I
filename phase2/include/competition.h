#pragma once

#include <cstdint>

namespace comp {

enum class Mode : uint8_t {
    Full = 0,  // S1 -> S2 -> S3 autonomous run (RGB: Cyan)
    S1   = 1,  // Section 1 Obstacle Field only (RGB: Blue)
    S2   = 2,  // Section 2 Maze standalone    (RGB: Purple)
    S3   = 3   // Section 3 Nine-Point Board   (RGB: Orange)
};

void begin();
void tick();                   // Call every loop(): handles MODE, CAL, START, section updates, & handoff
Mode mode();
void setMode(Mode m);
void nextMode();
const char* modeName(Mode m);
const char* modeColorName(Mode m);
void showIdleRgb();
bool anyActive();
void stopAll(const char* why);

}  // namespace comp
