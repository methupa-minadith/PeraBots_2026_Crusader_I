#include <Arduino.h>
#include "wifi_serial.h"

#include "cal_nvs.h"
#include "cli.h"
#include "competition.h"
#include "hal_drive.h"
#include "hal_sensors.h"
#include "hal_ui.h"
#include "i2c_bus.h"
#include "pins.h"
#include "robot_settings.h"
#include "section_board.h"
#include "section_maze.h"
#include "section_obstacle.h"

void setup() {
    // 1. Force motor driver STBY and control lines LOW immediately on boot
    hal::drive::safeBootPins();

    // 2. Start USB Serial (with bounded wait so battery-only boot is instant)
    Console.begin(cfg::SERIAL_BAUD);
    uint32_t waitStart = millis();
    while (!Console && (millis() - waitStart < 1500UL)) {
        delay(10);
    }

    // 3. Banner
    Console.printf("\r\n====================================================\r\n");
    Console.printf("Crusader - I | FW %s\r\n", cfg::FW_VERSION);
    Console.printf("PIN_LIFT=GPIO%u  PIN_RGB_LED=GPIO%u (verify via 'rgb 38'/'rgb 48')\r\n",
                  PIN_LIFT, PIN_RGB_LED);
    Console.printf("DIAG CLI + FULL S1 + S2 + S3 (MODE=FULL/S1/S2/S3, START, CAL)\r\n");
    Console.printf("====================================================\r\n");

    // 4. Bring up subsystems in order
    bool i2cOk = i2c::begin();
    Console.printf("[INIT] I2C Wire (SDA=%u, SCL=%u): %s\r\n",
                  PIN_I2C_SDA, PIN_I2C_SCL, i2cOk ? "OK" : "FAIL");

    bool imuBusOk = i2c::imuBegin();
    Console.printf("[INIT] I2C Wire1 IMU (SDA=%u, SCL=%u): %s\r\n",
                  PIN_IMU_SDA, PIN_IMU_SCL, imuBusOk ? "OK" : "FAIL");

    delay(50);
    bool uiOk = false;
    for (uint8_t attempt = 0; attempt < 3 && !uiOk; ++attempt) {
        uiOk = hal::ui::begin();
        if (!uiOk) {
            delay(20);
        }
    }
    Console.printf("[INIT] MCP23017 UI (0x%02X): %s\r\n",
                  I2C_ADDR_MCP23017, uiOk ? "OK" : "FAIL");

    hal::ui::battBegin();
    Console.printf("[INIT] Battery ADC (GPIO%u): OK (%.2f V)\r\n",
                  PIN_BATT_SENSE, hal::ui::battVolts());

    bool driveOk = hal::drive::begin();
    Console.printf("[INIT] Drive & Encoders: %s\r\n", driveOk ? "OK" : "FAIL");

    hal::sensors::line::begin();
    Console.printf("[INIT] Line Array (%u ch): OK\r\n", LINE_COUNT);

    uint8_t imuWho = 0;
    bool imuOk = hal::sensors::imu::begin(&imuWho);
    Console.printf("[INIT] MPU6050 IMU (Wire1 0x%02X, WHO_AM_I=0x%02X): %s\r\n",
                  I2C_ADDR_MPU6050, imuWho, imuOk ? "OK" : "FAIL");

    uint8_t tofCount = hal::sensors::tof::begin();
    Console.printf("[INIT] VL53L0X ToF (XSHUT GPB0-4 -> 0x30-0x34): %s (%u/%u found)\r\n",
                  (tofCount == TOF_COUNT) ? "OK" : "FAIL", tofCount, TOF_COUNT);

    uint8_t colorId = 0;
    bool colorOk = hal::sensors::color::begin(&colorId);
    Console.printf("[INIT] TCS34725 Color (0x%02X, ID=0x%02X): %s\r\n",
                  I2C_ADDR_TCS34725, colorId, colorOk ? "OK" : "FAIL");

    // 5. Load NVS calibration & persisted Section 2 clues
    cal::begin();

    // 6. Start wireless debug console (SoftAP + TCP :23 + Web :80) after sensors are up
    wifi_serial::setEstopCallback(comp::stopAll);
    if (cfg::WIFI_DEBUG_ON_BOOT) {
        wifi_serial::begin();
    }

    // 7. Short boot beep if MCP23017 is present
    if (uiOk) {
        hal::ui::beep(80, 0, 1);
    }

    // 8. Start interactive Serial CLI, Section 1/2/3 controllers, and Competition coordinator
    cli::begin();
    section1::begin();
    section2::begin();
    section3::begin();
    comp::begin();
}

void loop() {
    if (!comp::anyActive()) {
        cli::poll();
    }
    comp::tick();
    cli::service();
    delay(1);
}
