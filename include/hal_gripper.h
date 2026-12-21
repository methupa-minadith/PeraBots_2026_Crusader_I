#pragma once

#include <cstdint>

namespace hal::gripper {

enum class Servo {
    Grip,
    Lift
};

// Move servo smoothly toward deg. Passing degPerSec <= 0 uses the configured default speed.
void moveTo(Servo srv, float deg, float degPerSec = 0.0f);
void writeUs(Servo srv, float us);
void update();
void detach(Servo srv);

bool isAttached(Servo srv);
bool isMoving(Servo srv);
float angle(Servo srv);
float targetAngle(Servo srv);
float slewSpeed(Servo srv);
uint8_t pinOf(Servo srv);

// TODO(step2+): verified grip with GPA2 limit-switch 1-step retry

}  // namespace hal::gripper
