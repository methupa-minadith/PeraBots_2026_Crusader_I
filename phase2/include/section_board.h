#pragma once

namespace section3 {

void begin();
void update();                                       // Call every loop()
bool active();                                       // True while calibrating, picking up, placing, or exiting
void requestStartStandalone(bool fromCross = false); // Start S3 at RED doorway (+X) or pickup cross (+Y)
void requestStartPickupTest(bool isCyl, float distMm); // Test cube/cyl approach + grip + lift + carry + release
void startFromMaze();                                // Seamless autonomous handoff from S2 EXIT_DRIVE
void requestStop(const char* why);                   // Immediate E-stop -> IDLE
bool completed();                                    // True once robot reaches END zone
void clearCompleted();
const char* stateName();
void setUseLine(bool enable);                        // Runtime toggle: true=hybrid line+gyro, false=pure enc+gyro
bool useLine();
void printPlan();                                    // Preview decoded board + grid-line steps without moving

}  // namespace section3
