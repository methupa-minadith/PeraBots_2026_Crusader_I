#include "hal_ui.h"

#include <Arduino.h>

#include "i2c_bus.h"
#include "pins.h"
#include "robot_settings.h"

namespace hal::ui {

namespace {

// MCP23017 register addresses (IOCON.BANK = 0 default)
inline constexpr uint8_t REG_IODIRA = 0x00;
inline constexpr uint8_t REG_IODIRB = 0x01;
inline constexpr uint8_t REG_GPPUA  = 0x0C;
inline constexpr uint8_t REG_GPPUB  = 0x0D;
inline constexpr uint8_t REG_GPIOA  = 0x12;
inline constexpr uint8_t REG_OLATA  = 0x14;
inline constexpr uint8_t REG_OLATB  = 0x15;

inline constexpr uint8_t kInputCount  = 4;  // GPA0..GPA3
inline constexpr uint32_t kPollMs     = 5;

bool     gPresent    = false;
uint8_t  gOlatA      = 0x00;
uint8_t  gOlatB      = 0x00;
uint8_t  gRawGpioA   = 0x0F;
uint32_t gLastPollMs = 0;

bool     gStablePressed[kInputCount] = {};
bool     gLastRawPressed[kInputCount] = {};
uint32_t gLastChangeMs[kInputCount]   = {};
bool     gPressEdge[kInputCount]      = {};

struct BuzzerState {
    bool     active    = false;
    bool     phaseOn   = false;
    uint16_t onMs      = 0;
    uint16_t offMs     = 0;
    uint8_t  remaining = 0;
    uint32_t nextMs    = 0;
};

BuzzerState gBuzz;
uint8_t gRgbR = 255, gRgbG = 255, gRgbB = 255;

void writeOlatA() {
    if (!gPresent) {
        return;
    }
    (void)i2c::writeReg(I2C_ADDR_MCP23017, REG_OLATA, gOlatA);
}

bool writeOlatB() {
    if (!gPresent) {
        return false;
    }
    return i2c::writeReg(I2C_ADDR_MCP23017, REG_OLATB, gOlatB);
}

void setBuzzerPin(bool on) {
    if (on) {
        gOlatA |= static_cast<uint8_t>(1U << MCP_BIT_BUZZER);
    } else {
        gOlatA &= static_cast<uint8_t>(~(1U << MCP_BIT_BUZZER));
    }
    writeOlatA();
}

}  // namespace

bool begin() {
    gOlatA = 0x00;
    gOlatB = 0x00;
    bool ok = true;
    // GPA0-3 inputs, GPA4-7 outputs (GPA7 is output-only on current MCP23017 silicon)
    ok = ok && i2c::writeReg(I2C_ADDR_MCP23017, REG_IODIRA, 0x0F);
    // GPB0-4 outputs (VL53L0X XSHUT), GPB5-6 unused inputs, GPB7 output-only
    ok = ok && i2c::writeReg(I2C_ADDR_MCP23017, REG_IODIRB, 0x60);
    ok = ok && i2c::writeReg(I2C_ADDR_MCP23017, REG_GPPUA,  0x0F);
    ok = ok && i2c::writeReg(I2C_ADDR_MCP23017, REG_GPPUB,  0x60);
    ok = ok && i2c::writeReg(I2C_ADDR_MCP23017, REG_OLATA,  0x00);
    // Immediately drive GPB0-4 LOW so all 5 VL53L0X sensors enter shutdown
    ok = ok && i2c::writeReg(I2C_ADDR_MCP23017, REG_OLATB,  0x00);

    gPresent = ok;
    gLastPollMs = millis();

    if (gPresent) {
        uint8_t val = 0x0F;
        if (i2c::readReg(I2C_ADDR_MCP23017, REG_GPIOA, val)) {
            gRawGpioA = val;
            uint32_t now = millis();
            for (uint8_t i = 0; i < kInputCount; ++i) {
                bool p = ((val >> i) & 0x01U) == 0;
                gStablePressed[i]  = p;
                gLastRawPressed[i] = p;
                gLastChangeMs[i]   = now;
                gPressEdge[i]      = false;
            }
        }
    }
    return gPresent;
}

void update() {
    uint32_t now = millis();

    if (gPresent && (now - gLastPollMs >= kPollMs)) {
        gLastPollMs = now;
        uint8_t val = 0;
        if (i2c::readReg(I2C_ADDR_MCP23017, REG_GPIOA, val)) {
            gRawGpioA = val;
            for (uint8_t i = 0; i < kInputCount; ++i) {
                bool rawP = ((val >> i) & 0x01U) == 0;  // active-LOW
                if (rawP != gLastRawPressed[i]) {
                    gLastRawPressed[i] = rawP;
                    gLastChangeMs[i] = now;
                } else if (rawP != gStablePressed[i] &&
                           (now - gLastChangeMs[i] >= cfg::BUTTON_DEBOUNCE_MS)) {
                    gStablePressed[i] = rawP;
                    if (rawP) {
                        gPressEdge[i] = true;
                    }
                }
            }
        }
    }

    if (gBuzz.active && static_cast<int32_t>(now - gBuzz.nextMs) >= 0) {
        if (gBuzz.phaseOn) {
            setBuzzerPin(false);
            gBuzz.phaseOn = false;
            if (gBuzz.remaining > 0) {
                --gBuzz.remaining;
            }
            if (gBuzz.remaining == 0) {
                gBuzz.active = false;
            } else {
                gBuzz.nextMs = now + gBuzz.offMs;
            }
        } else {
            setBuzzerPin(true);
            gBuzz.phaseOn = true;
            gBuzz.nextMs = now + gBuzz.onMs;
        }
    }
}

bool present() {
    return gPresent;
}

bool pressed(uint8_t bit) {
    if (bit >= kInputCount) {
        return false;
    }
    return gStablePressed[bit];
}

bool takePressEdge(uint8_t bit) {
    if (bit >= kInputCount) {
        return false;
    }
    bool edge = gPressEdge[bit];
    gPressEdge[bit] = false;
    return edge;
}

uint8_t rawGpioA() {
    return gRawGpioA;
}

bool limitPressed() {
    return pressed(MCP_BIT_LIMIT);
}

void setLed(uint8_t bit, bool on) {
    if (bit != MCP_BIT_LED_GREEN && bit != MCP_BIT_LED_BLUE) {
        return;
    }
    if (on) {
        gOlatA |= static_cast<uint8_t>(1U << bit);
    } else {
        gOlatA &= static_cast<uint8_t>(~(1U << bit));
    }
    writeOlatA();
}

void setRgb(uint8_t r, uint8_t g, uint8_t b) {
    if (r == gRgbR && g == gRgbG && b == gRgbB) {
        return;
    }
    gRgbR = r;
    gRgbG = g;
    gRgbB = b;
    rgbLedWrite(PIN_RGB_LED, r, g, b);
}

void buzzerOn(bool on) {
    gBuzz.active = false;
    gBuzz.phaseOn = false;
    gBuzz.remaining = 0;
    setBuzzerPin(on);
}

void beep(uint16_t onMs, uint16_t offMs, uint8_t count) {
    if (!gPresent || count == 0 || onMs == 0) {
        return;
    }
    gBuzz.active    = true;
    gBuzz.phaseOn   = true;
    gBuzz.onMs      = onMs;
    gBuzz.offMs     = offMs;
    gBuzz.remaining = count;
    gBuzz.nextMs    = millis() + onMs;
    setBuzzerPin(true);
}

bool buzzerBusy() {
    return gBuzz.active;
}

bool setXshutAllLow() {
    if (!gPresent) {
        return false;
    }
    bool ok = i2c::writeReg(I2C_ADDR_MCP23017, REG_IODIRB, 0x60);
    gOlatB &= static_cast<uint8_t>(~MCP_XSHUT_MASK);
    ok = ok && writeOlatB();
    return ok;
}

bool setXshut(uint8_t idx, bool high) {
    if (!gPresent || idx >= TOF_COUNT) {
        return false;
    }
    uint8_t mask = static_cast<uint8_t>(1U << MCP_BIT_XSHUT[idx]);
    if (high) {
        gOlatB |= mask;
    } else {
        gOlatB &= static_cast<uint8_t>(~mask);
    }
    return writeOlatB();
}

uint8_t xshutMask() {
    return static_cast<uint8_t>(gOlatB & MCP_XSHUT_MASK);
}

void battBegin() {
    analogSetPinAttenuation(PIN_BATT_SENSE, ADC_11db);
    for (uint8_t i = 0; i < LINE_COUNT; ++i) {
        analogSetPinAttenuation(PIN_LINE[i], ADC_11db);
    }
}

float battAdcMv() {
    uint32_t sum = 0;
    for (uint8_t i = 0; i < cfg::BATT_SAMPLES; ++i) {
        sum += analogReadMilliVolts(PIN_BATT_SENSE);
    }
    return static_cast<float>(sum) / static_cast<float>(cfg::BATT_SAMPLES);
}

float battVolts() {
    return (battAdcMv() / 1000.0f) * cfg::BATT_DIVIDER_RATIO * cfg::BATT_CAL_FACTOR;
}

bool battLow() {
    return battVolts() < cfg::BATT_LOW_V;
}

}  // namespace hal::ui
