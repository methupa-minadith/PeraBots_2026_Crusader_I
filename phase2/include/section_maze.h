#pragma once

namespace section2 {

void begin();
void update();                         // Call every loop()
bool active();                         // True while calibrating, exploring, or exiting maze
void requestStartStandalone();         // Start S2 at cell (0,0) facing NORTH (run2 / MODE=S2)
void startFromTransition();            // Seamless autonomous handoff from S1 RED corridor
void requestStop(const char* why);     // Immediate E-stop -> IDLE
bool completed();                      // True if last run finished & saved clues
void clearCompleted();
const char* stateName();
void printMap();                       // Print 9x4 ASCII maze, shortest path, and 4 clues

}  // namespace section2
