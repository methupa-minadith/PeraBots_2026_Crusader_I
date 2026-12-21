#pragma once

#include <cstdint>

#include "pins.h"

namespace hal::sensors {

namespace line {
struct State {
    uint16_t raw[LINE_COUNT]  = {};  // Raw RC us (or ADC 0..4095)
    uint16_t norm[LINE_COUNT] = {};  // Normalized 0..1000 (1000 = black, ordered Left..Right)
    int16_t  pos              = 0;   // -3500 (left) .. +3500 (right) of dominant line cluster
    uint8_t  blackCount       = 0;   // Number of channels >= LINE_BLACK_THRESH_NORM
    bool     onLine           = false;
    bool     atCross          = false;  // >= LINE_CROSS_MIN_CH channels on black (T / Cross)
    bool     leftBranch       = false;  // Left outer half sees black (90 deg left corner / T)
    bool     rightBranch      = false;  // Right outer half sees black (90 deg right corner / T)
};

void begin();
void readRaw(uint16_t out[LINE_COUNT]);
void readRcUs(uint16_t outUs[LINE_COUNT], uint16_t timeoutUs = 2500);
State readState();
int16_t position(const uint16_t raw[LINE_COUNT], bool* detected);
}  // namespace line

namespace imu {
bool begin(uint8_t* whoami = nullptr);
bool present();
uint8_t lastWhoAmI();
bool readRaw(int16_t a[3], int16_t g[3], int16_t* tempRaw);
bool calibrateGyroBias(float* outBx = nullptr, float* outBy = nullptr, float* outBz = nullptr);
void setGyroBiasZ(float bz);
void getGyroBias(float& bx, float& by, float& bz);
void resetYaw();
float updateYaw();
float yawDeg();
}  // namespace imu

namespace tof {
uint8_t begin();
int16_t readMm(uint8_t idx);
bool poll(uint8_t idx, int16_t& mm);
bool present(uint8_t idx);
uint8_t countPresent();
}  // namespace tof

namespace color {
bool begin(uint8_t* id = nullptr);
bool present();
uint8_t lastId();
bool read(uint16_t& c, uint16_t& r, uint16_t& g, uint16_t& b);
const char* classify(uint16_t c, uint16_t r, uint16_t g, uint16_t b);  // provisional
}  // namespace color

}  // namespace hal::sensors
