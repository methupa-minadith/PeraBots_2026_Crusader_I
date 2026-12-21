#pragma once

#include <cstdint>

namespace hal::ui {

bool begin();
void update();

bool present();
bool pressed(uint8_t bit);
bool takePressEdge(uint8_t bit);
uint8_t rawGpioA();
bool limitPressed();

void setLed(uint8_t bit, bool on);
void setRgb(uint8_t r, uint8_t g, uint8_t b);
void buzzerOn(bool on);
void beep(uint16_t onMs, uint16_t offMs, uint8_t count);
bool buzzerBusy();

// MCP23017 Port B (GPB0..GPB4) VL53L0X XSHUT controls
bool setXshutAllLow();
bool setXshut(uint8_t idx, bool high);
uint8_t xshutMask();

void battBegin();
float battAdcMv();
float battVolts();
bool battLow();

}  // namespace hal::ui
