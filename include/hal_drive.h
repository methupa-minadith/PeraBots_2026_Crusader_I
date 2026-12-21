#pragma once

#include <cstdint>

namespace hal::drive {

void safeBootPins();
bool begin();

void setMotors(int16_t left, int16_t right, uint32_t timeoutMs);
void stop();
void update();
bool isActive();

int32_t encLeft();
int32_t encRight();
void encReset();

// TODO(step2+): trapezoid speed ramping and straight/turn closed-loop primitives

}  // namespace hal::drive
