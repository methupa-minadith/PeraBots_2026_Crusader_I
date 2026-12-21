#pragma once

#include <Arduino.h>
#include <cstdint>

// Undefine variant macro from pins_arduino.h so PIN_RGB_LED is controlled here
#ifdef PIN_RGB_LED
#undef PIN_RGB_LED
#endif

// ============================================================================
// Crusader - I (ESP32-S3-DevKitC-1 N16R8) Hardware Pinout & Bus Addresses
// ============================================================================

// Drive (TB6612FNG)
inline constexpr uint8_t PIN_AIN1 = 11;
inline constexpr uint8_t PIN_AIN2 = 12;
inline constexpr uint8_t PIN_PWMA = 13;
inline constexpr uint8_t PIN_BIN1 = 14;
inline constexpr uint8_t PIN_BIN2 = 15;
inline constexpr uint8_t PIN_PWMB = 16;
inline constexpr uint8_t PIN_STBY = 47;

// Encoders (x4 quadrature, 3.3 V)
inline constexpr uint8_t PIN_ENC_L_A = 39;
inline constexpr uint8_t PIN_ENC_L_B = 40;
inline constexpr uint8_t PIN_ENC_R_A = 41;
inline constexpr uint8_t PIN_ENC_R_B = 42;

// Line Sensor Array (8-channel QTR-8A clone, D1..D8 left to right)
inline constexpr uint8_t LINE_COUNT = 8;
inline constexpr uint8_t PIN_LINE[LINE_COUNT] = {1, 2, 4, 5, 6, 7, 8, 10};

// Battery Voltage Sense (47k / 12k divider)
inline constexpr uint8_t PIN_BATT_SENSE = 9;

// Servos & Onboard RGB LED
inline constexpr uint8_t PIN_GRIP = 21;

inline constexpr uint8_t PIN_RGB_CANDIDATE_A = 38;
inline constexpr uint8_t PIN_RGB_CANDIDATE_B = 48;

// DAY-2 CHECK: run 'rgb 38' / 'rgb 48'; whichever lights the onboard LED is PIN_RGB_LED, set PIN_LIFT to the OTHER one
inline constexpr uint8_t PIN_RGB_LED = 48;
inline constexpr uint8_t PIN_LIFT    = 38;

static_assert((PIN_LIFT == 38 && PIN_RGB_LED == 48) ||
              (PIN_LIFT == 48 && PIN_RGB_LED == 38),
              "PIN_LIFT and PIN_RGB_LED must be assigned to 38 and 48 (mutually exclusive)");

// Main I2C Bus (Wire: MCP23017, TCS34725, 5x VL53L0X)
inline constexpr uint8_t PIN_I2C_SDA = 17;
inline constexpr uint8_t PIN_I2C_SCL = 18;

// Wire1 on GPIO 19/20; Serial uses UART0 USB-C port (COM8, CDC_ON_BOOT=0), GPIO 43/44 reserved for UART0
inline constexpr uint8_t PIN_IMU_SDA = 19;
inline constexpr uint8_t PIN_IMU_SCL = 20;

// I2C 7-bit Addresses (Wire GPIO17/18: MCP23017, TCS34725, 5x VL53L0X; Wire1 GPIO19/20: MPU6050)
inline constexpr uint8_t I2C_ADDR_MPU6050         = 0x68;
inline constexpr uint8_t I2C_ADDR_MCP23017        = 0x20;
inline constexpr uint8_t I2C_ADDR_VL53L0X_DEFAULT = 0x29;
inline constexpr uint8_t I2C_ADDR_TCS34725        = 0x29;

// VL53L0X Assigned Target Addresses (via MCP23017 Port B XSHUT boot sequence)
inline constexpr uint8_t TOF_COUNT               = 5;
inline constexpr uint8_t I2C_ADDR_TOF_BASE       = 0x30;
inline constexpr uint8_t I2C_ADDR_TOF_FRONT      = 0x30;
inline constexpr uint8_t I2C_ADDR_TOF_FRONT_LEFT = 0x31;
inline constexpr uint8_t I2C_ADDR_TOF_FRONT_RIGHT = 0x32;
inline constexpr uint8_t I2C_ADDR_TOF_LEFT       = 0x33;
inline constexpr uint8_t I2C_ADDR_TOF_RIGHT      = 0x34;
inline constexpr uint8_t I2C_ADDR_TOF[TOF_COUNT] = {
    I2C_ADDR_TOF_FRONT,
    I2C_ADDR_TOF_FRONT_LEFT,
    I2C_ADDR_TOF_FRONT_RIGHT,
    I2C_ADDR_TOF_LEFT,
    I2C_ADDR_TOF_RIGHT
};
inline constexpr const char* TOF_NAMES[TOF_COUNT] = {"F0", "FL+45", "FR-45", "L+90", "R-90"};

// MCP23017 Port A (GPA0..GPA6) Bit Assignments
inline constexpr uint8_t MCP_BIT_START     = 0;
inline constexpr uint8_t MCP_BIT_CAL       = 1;
inline constexpr uint8_t MCP_BIT_LIMIT     = 2;
inline constexpr uint8_t MCP_BIT_MODE      = 3;
inline constexpr uint8_t MCP_BIT_LED_GREEN = 4;
inline constexpr uint8_t MCP_BIT_LED_BLUE  = 5;
inline constexpr uint8_t MCP_BIT_BUZZER    = 6;

// MCP23017 Port B (GPB0..GPB4) VL53L0X XSHUT Bit Assignments
inline constexpr uint8_t MCP_BIT_XSHUT_FRONT       = 0;
inline constexpr uint8_t MCP_BIT_XSHUT_FRONT_LEFT  = 1;
inline constexpr uint8_t MCP_BIT_XSHUT_FRONT_RIGHT = 2;
inline constexpr uint8_t MCP_BIT_XSHUT_LEFT        = 3;
inline constexpr uint8_t MCP_BIT_XSHUT_RIGHT       = 4;
inline constexpr uint8_t MCP_BIT_XSHUT[TOF_COUNT]  = {
    MCP_BIT_XSHUT_FRONT,
    MCP_BIT_XSHUT_FRONT_LEFT,
    MCP_BIT_XSHUT_FRONT_RIGHT,
    MCP_BIT_XSHUT_LEFT,
    MCP_BIT_XSHUT_RIGHT
};
inline constexpr uint8_t MCP_XSHUT_MASK = 0x1F;  // GPB0..GPB4

// ============================================================================
// Compile-time Guard Against Restricted ESP32-S3 GPIOs
// ============================================================================
constexpr bool isRestrictedPin(uint8_t p) {
    // GPIO 43/44 are reserved for UART0 Serial (COM8, CDC_ON_BOOT=0);
    // GPIO 19/20 are repurposed for Wire1 IMU (bench-verified 8/8).
    return p == 0 || p == 3 ||
           p == 35 || p == 36 || p == 37 ||
           p == 43 || p == 44 ||
           p == 45 || p == 46;
}

constexpr bool allLinePinsAllowed() {
    for (uint8_t i = 0; i < LINE_COUNT; ++i) {
        if (isRestrictedPin(PIN_LINE[i])) {
            return false;
        }
    }
    return true;
}

static_assert(!isRestrictedPin(PIN_AIN1));
static_assert(!isRestrictedPin(PIN_AIN2));
static_assert(!isRestrictedPin(PIN_PWMA));
static_assert(!isRestrictedPin(PIN_BIN1));
static_assert(!isRestrictedPin(PIN_BIN2));
static_assert(!isRestrictedPin(PIN_PWMB));
static_assert(!isRestrictedPin(PIN_STBY));

static_assert(!isRestrictedPin(PIN_ENC_L_A));
static_assert(!isRestrictedPin(PIN_ENC_L_B));
static_assert(!isRestrictedPin(PIN_ENC_R_A));
static_assert(!isRestrictedPin(PIN_ENC_R_B));

static_assert(allLinePinsAllowed());

static_assert(!isRestrictedPin(PIN_BATT_SENSE));
static_assert(!isRestrictedPin(PIN_GRIP));
static_assert(!isRestrictedPin(PIN_RGB_CANDIDATE_A));
static_assert(!isRestrictedPin(PIN_RGB_CANDIDATE_B));
static_assert(!isRestrictedPin(PIN_RGB_LED));
static_assert(!isRestrictedPin(PIN_LIFT));

static_assert(!isRestrictedPin(PIN_I2C_SDA));
static_assert(!isRestrictedPin(PIN_I2C_SCL));
static_assert(!isRestrictedPin(PIN_IMU_SDA));
static_assert(!isRestrictedPin(PIN_IMU_SCL));
