#pragma once

#include <cstddef>
#include <cstdint>

namespace i2c {

// Main I2C bus: Wire (SDA=GPIO17, SCL=GPIO18) -> MCP23017, TCS34725, 5x VL53L0X
bool begin();
bool probe(uint8_t addr);
uint8_t probeCode(uint8_t addr);
bool writeReg(uint8_t addr, uint8_t reg, uint8_t val);
bool readRegs(uint8_t addr, uint8_t reg, uint8_t* buf, size_t n);
bool readReg(uint8_t addr, uint8_t reg, uint8_t& out);

// Dedicated IMU I2C bus: Wire1 (SDA=GPIO19, SCL=GPIO20) -> MPU6050
bool imuBegin();
bool imuProbe(uint8_t addr);
bool imuWriteReg(uint8_t addr, uint8_t reg, uint8_t val);
bool imuReadRegs(uint8_t addr, uint8_t reg, uint8_t* buf, size_t n);
bool imuReadReg(uint8_t addr, uint8_t reg, uint8_t& out);

// Scan both Wire (GPIO17/18) and Wire1 (GPIO19/20) across 0x01..0x7E
void scanPrint();

}  // namespace i2c
