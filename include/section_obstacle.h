#pragma once

namespace section1 {

void begin();
void update();                     // Call every loop()
bool active();                     // True in CALIB/ARMED/drive states
void requestStart();               // Triggered by START button edge or CLI "run1"
void requestStop(const char* why); // Immediate E-stop -> IDLE
bool completed();                  // True if last run reached Section 2 entrance
void clearCompleted();
const char* stateName();
void printMap();                   // Dump compact ASCII occupancy grid & last A* path

}  // namespace section1
