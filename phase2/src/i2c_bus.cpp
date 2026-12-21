#include "i2c_bus.h"

#include <Arduino.h>
#include "wifi_serial.h"
#include <Wire.h>
#include <driver/gpio.h>
#include <soc/usb_serial_jtag_reg.h>

#include "pins.h"
#include "robot_settings.h"

namespace i2c {

namespace {

bool gImuBusStarted = false;

const char* knownMainDeviceName(uint8_t addr) {
    switch (addr) {
        case I2C_ADDR_MCP23017:        return "MCP23017 (UI + XSHUT GPB0-4)";
        case I2C_ADDR_TCS34725:        return "TCS34725 Color (or unassigned VL53L0X)";
        case I2C_ADDR_TOF_FRONT:       return "VL53L0X F0 (GPB0)";
        case I2C_ADDR_TOF_FRONT_LEFT:  return "VL53L0X FL+45 (GPB1)";
        case I2C_ADDR_TOF_FRONT_RIGHT: return "VL53L0X FR-45 (GPB2)";
        case I2C_ADDR_TOF_LEFT:        return "VL53L0X L+90 (GPB3)";
        case I2C_ADDR_TOF_RIGHT:       return "VL53L0X R-90 (GPB4)";
        default:                       return nullptr;
    }
}

const char* knownImuDeviceName(uint8_t addr) {
    switch (addr) {
        case I2C_ADDR_MPU6050: return "MPU6050 IMU";
        default:               return nullptr;
    }
}

uint8_t probeBusCode(TwoWire& bus, uint8_t addr) {
    bus.beginTransmission(addr);
    return bus.endTransmission();
}

bool probeBus(TwoWire& bus, uint8_t addr) {
    return probeBusCode(bus, addr) == 0;
}

bool writeRegBus(TwoWire& bus, uint8_t addr, uint8_t reg, uint8_t val) {
    bus.beginTransmission(addr);
    bus.write(reg);
    bus.write(val);
    return bus.endTransmission() == 0;
}

bool readRegsBus(TwoWire& bus, uint8_t addr, uint8_t reg, uint8_t* buf, size_t n) {
    bus.beginTransmission(addr);
    bus.write(reg);
    if (bus.endTransmission(false) != 0) {
        return false;
    }
    size_t got = bus.requestFrom(addr, n, true);
    if (got < n) {
        while (bus.available() > 0) {
            (void)bus.read();
        }
        return false;
    }
    for (size_t i = 0; i < n; ++i) {
        buf[i] = static_cast<uint8_t>(bus.read());
    }
    return true;
}

}  // namespace

bool begin() {
    bool ok = Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, cfg::I2C_FREQ_HZ);
    Wire.setTimeOut(cfg::I2C_TIMEOUT_MS);
    return ok;
}

bool probe(uint8_t addr) {
    return probeBus(Wire, addr);
}

uint8_t probeCode(uint8_t addr) {
    return probeBusCode(Wire, addr);
}

bool writeReg(uint8_t addr, uint8_t reg, uint8_t val) {
    return writeRegBus(Wire, addr, reg, val);
}

bool readRegs(uint8_t addr, uint8_t reg, uint8_t* buf, size_t n) {
    return readRegsBus(Wire, addr, reg, buf, n);
}

bool readReg(uint8_t addr, uint8_t reg, uint8_t& out) {
    return readRegsBus(Wire, addr, reg, &out, 1);
}

bool imuBegin() {
    if (gImuBusStarted) {
        return true;
    }
    // Release GPIO 19/20 from the ESP32-S3 USB-Serial-JTAG PHY so they act as clean I2C pins
    CLEAR_PERI_REG_MASK(USB_SERIAL_JTAG_CONF0_REG, USB_SERIAL_JTAG_USB_PAD_ENABLE);
    gpio_reset_pin(static_cast<gpio_num_t>(PIN_IMU_SDA));
    gpio_reset_pin(static_cast<gpio_num_t>(PIN_IMU_SCL));

    bool ok = Wire1.begin(PIN_IMU_SDA, PIN_IMU_SCL, cfg::I2C_FREQ_HZ);
    Wire1.setTimeOut(cfg::I2C_TIMEOUT_MS);
    gImuBusStarted = ok;
    return ok;
}

bool imuProbe(uint8_t addr) {
    return probeBus(Wire1, addr);
}

bool imuWriteReg(uint8_t addr, uint8_t reg, uint8_t val) {
    return writeRegBus(Wire1, addr, reg, val);
}

bool imuReadRegs(uint8_t addr, uint8_t reg, uint8_t* buf, size_t n) {
    return readRegsBus(Wire1, addr, reg, buf, n);
}

bool imuReadReg(uint8_t addr, uint8_t reg, uint8_t& out) {
    return readRegsBus(Wire1, addr, reg, &out, 1);
}

void scanPrint() {
    bool foundMain[128] = {};
    bool foundImu[128]  = {};

    Console.printf("=== I2C Wire Scan 0x01..0x7E (SDA=%u, SCL=%u, %lu Hz) ===\r\n",
                  PIN_I2C_SDA, PIN_I2C_SCL, static_cast<unsigned long>(cfg::I2C_FREQ_HZ));

    uint8_t mainCount = 0;
    for (uint8_t addr = 0x01; addr <= 0x7E; ++addr) {
        if (probe(addr)) {
            foundMain[addr] = true;
            ++mainCount;
            const char* name = knownMainDeviceName(addr);
            if (name != nullptr) {
                Console.printf("  0x%02X  (%s)\r\n", addr, name);
            } else {
                Console.printf("  0x%02X\r\n", addr);
            }
        }
    }
    if (mainCount == 0) {
        Console.printf("  (no devices found)\r\n");
    }

    (void)imuBegin();
    Console.printf("=== I2C Wire1 Scan 0x01..0x7E (SDA=%u, SCL=%u, %lu Hz) ===\r\n",
                  PIN_IMU_SDA, PIN_IMU_SCL, static_cast<unsigned long>(cfg::I2C_FREQ_HZ));

    uint8_t imuCount = 0;
    for (uint8_t addr = 0x01; addr <= 0x7E; ++addr) {
        if (imuProbe(addr)) {
            foundImu[addr] = true;
            ++imuCount;
            const char* name = knownImuDeviceName(addr);
            if (name != nullptr) {
                Console.printf("  0x%02X  (%s)\r\n", addr, name);
            } else {
                Console.printf("  0x%02X\r\n", addr);
            }
        }
    }
    if (imuCount == 0) {
        uint8_t err68 = probeBusCode(Wire1, I2C_ADDR_MPU6050);
        int sdaLvl = gpio_get_level(static_cast<gpio_num_t>(PIN_IMU_SDA));
        int sclLvl = gpio_get_level(static_cast<gpio_num_t>(PIN_IMU_SCL));
        Console.printf("  (no devices found | 0x68 err=%u, idle SDA=%d SCL=%d)\r\n",
                      err68, sdaLvl, sclLvl);
    }

    static constexpr uint8_t kExpectedMain[] = {
        I2C_ADDR_MCP23017,
        I2C_ADDR_TCS34725,
        I2C_ADDR_TOF_FRONT,
        I2C_ADDR_TOF_FRONT_LEFT,
        I2C_ADDR_TOF_FRONT_RIGHT,
        I2C_ADDR_TOF_LEFT,
        I2C_ADDR_TOF_RIGHT
    };

    uint8_t mainOk = 0;
    for (uint8_t a : kExpectedMain) {
        if (foundMain[a]) {
            ++mainOk;
        }
    }
    uint8_t imuOk = foundImu[I2C_ADDR_MPU6050] ? 1U : 0U;
    uint8_t totalOk = static_cast<uint8_t>(mainOk + imuOk);

    Console.printf("Expected devices present: %u/8 (Wire: %u/7 [0x20, 0x29, 0x30-0x34] | Wire1: %u/1 [0x68])\r\n",
                  totalOk, mainOk, imuOk);
}

}  // namespace i2c
