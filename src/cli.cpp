#include "cli.h"

#include <Arduino.h>
#include "wifi_serial.h"
#include <cctype>
#include <cstdlib>
#include <cstring>

#include "cal_nvs.h"
#include "competition.h"
#include "hal_drive.h"
#include "hal_gripper.h"
#include "hal_sensors.h"
#include "hal_ui.h"
#include "i2c_bus.h"
#include "pins.h"
#include "robot_settings.h"
#include "section_board.h"
#include "section_maze.h"
#include "section_obstacle.h"

namespace cli {

namespace {

inline constexpr size_t kLineBufSize = 96;
inline constexpr size_t kMaxTokens   = 6;

char   gLineBuf[kLineBufSize] = {};
size_t gLineLen               = 0;
bool   gLastWasCr             = false;

void drainSerial() {
    while (Console.available() > 0) {
        (void)Console.read();
    }
}

bool parseLong(const char* s, long& out) {
    if (s == nullptr || *s == '\0') {
        return false;
    }
    char* end = nullptr;
    long v = strtol(s, &end, 10);
    if (end == s || *end != '\0') {
        return false;
    }
    out = v;
    return true;
}

bool parseFloat(const char* s, float& out) {
    if (s == nullptr || *s == '\0') {
        return false;
    }
    char* end = nullptr;
    float v = strtof(s, &end);
    if (end == s || *end != '\0') {
        return false;
    }
    out = v;
    return true;
}

bool eqIgnoreCase(const char* a, const char* b) {
    if (a == nullptr || b == nullptr) {
        return false;
    }
    while (*a != '\0' && *b != '\0') {
        if (tolower(static_cast<unsigned char>(*a)) != tolower(static_cast<unsigned char>(*b))) {
            return false;
        }
        ++a;
        ++b;
    }
    return *a == '\0' && *b == '\0';
}

template <typename Fn>
void stream(uint32_t periodMs, Fn&& fn) {
    Console.printf("(press Enter to stop)\r\n");
    drainSerial();

    uint32_t lastMs = millis() - periodMs;
    while (true) {
        service();
        uint32_t now = millis();
        if (now - lastMs >= periodMs) {
            lastMs = now;
            fn();
        }
        if (Console.available() > 0) {
            delay(5);
            drainSerial();
            break;
        }
        delay(1);
    }
    Console.printf("--- stopped ---\r\n");
}

void printHelp() {
    Console.printf("\r\n=== Crusader - I Bench Diagnostic CLI ===\r\n");
    Console.printf("  help                              Show this command list\r\n");
    Console.printf("  rgb <38|48> [r g b]               Test onboard RGB LED pin (default 0 50 0)\r\n");
    Console.printf("  i2cscan [raw]                     Run XSHUT ToF init + scan Wire (17/18) & Wire1 (19/20)\r\n");
    Console.printf("  ui                                Stream MCP23017 buttons + LED/buzzer mirror\r\n");
    Console.printf("  led <green|blue> <on|off>         Toggle MCP23017 indicator LED\r\n");
    Console.printf("  buzz [ms] [count]                 Non-blocking buzzer pattern (default 200 1)\r\n");
    Console.printf("  batt [stream]                     Read battery ADC mV and pack voltage\r\n");
    Console.printf("  grip [deg|open|cube|cyl|off|us N] [deg/s] Query or smoothly move grip servo (GPIO%u)\r\n", PIN_GRIP);
    Console.printf("  lift [deg|pickup|carry|stow|off|us N] [deg/s] Query or smoothly move lift servo (GPIO%u)\r\n", PIN_LIFT);
    Console.printf("  motor <L%%> <R%%> [ms]              Run motors -100..100%% (default 800 ms, max 5000)\r\n");
    Console.printf("  stop                              Stop motors and detach both servos\r\n");
    Console.printf("  enc [reset]                       Stream encoder counts & counts/s (or reset)\r\n");
    Console.printf("  line [rc|adc]                     Stream 8-ch calibrated line state (pos, cross, L/R) or raw ADC\r\n");
    Console.printf("  linecal                           5s white+black line sweep calibration -> NVS\r\n");
    Console.printf("  imu [cal|yaw]                     Stream IMU / calibrate bias / integrate yaw\r\n");
    Console.printf("  tof [0-4]                         Stream all 5 VL53L0X (0x30-0x34) or one sensor\r\n");
    Console.printf("  color                             Stream TCS34725 CRGB, ratios, classification\r\n");
    Console.printf("  diag                              Non-moving hardware self-test table\r\n");
    Console.printf("  mode [full|s1|s2|s3]              Show or set competition MODE (also MODE button)\r\n");
    Console.printf("  cal [reset]                       Run quick gyro+white calibration to NVS (or reset)\r\n");
    Console.printf("  run1                              Arm Section 1 A* obstacle run\r\n");
    Console.printf("  s1map                             Print Section 1 ASCII occupancy grid & A* path\r\n");
    Console.printf("  run2                              Arm Section 2 9x4 maze exploration standalone\r\n");
    Console.printf("  s2map                             Print Section 2 9x4 maze, shortest path, & clues\r\n");
    Console.printf("  run3 [cross]                      Arm Section 3 board run (from RED doorway, or 'cross' facing board)\r\n");
    Console.printf("  picktest <cube|cyl> [dist_mm]     Test cube/cyl pickup+carry+drop (default 360 mm; 0=stationary)\r\n");
    Console.printf("  s3plan                            Preview Section 3 decoded board & grid-line steps\r\n");
    Console.printf("  s3mode [line|enc]                 Toggle Section 3 hybrid line-follow vs pure encoder+gyro mode\r\n");
    Console.printf("  clues [B G R L | clear]           Show, manually set, or clear NVS maze clues\r\n");
    Console.printf("  wifi [on|off|status]              Control wireless debug SoftAP (Web :80 & TCP :23)\r\n");
    Console.printf("  s                                 E-stop active section (also works mid-run without Enter)\r\n");
}

void cmdRgb(int argc, char* argv[]) {
    if (argc < 2) {
        Console.printf("Usage: rgb <38|48> [r g b]\r\n");
        return;
    }
    long pinL = 0;
    if (!parseLong(argv[1], pinL) ||
        (pinL != PIN_RGB_CANDIDATE_A && pinL != PIN_RGB_CANDIDATE_B)) {
        Console.printf("ERR: pin must be %u or %u\r\n", PIN_RGB_CANDIDATE_A, PIN_RGB_CANDIDATE_B);
        return;
    }
    uint8_t pin = static_cast<uint8_t>(pinL);

    uint8_t r = 0, g = 50, b = 0;
    if (argc >= 5) {
        long rl = 0, gl = 0, bl = 0;
        if (!parseLong(argv[2], rl) || !parseLong(argv[3], gl) || !parseLong(argv[4], bl)) {
            Console.printf("ERR: invalid RGB values\r\n");
            return;
        }
        auto clampU8 = [](long v) -> uint8_t {
            if (v < 0) return 0;
            if (v > 255) return 255;
            return static_cast<uint8_t>(v);
        };
        r = clampU8(rl);
        g = clampU8(gl);
        b = clampU8(bl);
    } else if (argc != 2) {
        Console.printf("Usage: rgb <38|48> [r g b]\r\n");
        return;
    }

    if (pin == PIN_LIFT && hal::gripper::isAttached(hal::gripper::Servo::Lift)) {
        hal::gripper::detach(hal::gripper::Servo::Lift);
    }

    Console.printf("WARN: Unplug the lift servo signal or power off Buck 2 during this test!\r\n");
    Console.printf("Driving RGB LED candidate GPIO%u with (%u, %u, %u) for 2000 ms...\r\n", pin, r, g, b);

    rgbLedWrite(pin, r, g, b);
    uint32_t startMs = millis();
    while (millis() - startMs < 2000UL) {
        service();
        delay(1);
    }
    rgbLedWrite(pin, 0, 0, 0);
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);

    Console.printf("Done. If the onboard LED lit -> this pin is the RGB LED -> PIN_LIFT must be the other pin (edit pins.h)\r\n");
}

void cmdI2cScan(int argc, char* argv[]) {
    bool rawOnly = (argc >= 2 && eqIgnoreCase(argv[1], "raw"));
    if (!rawOnly) {
        Console.printf("Running VL53L0X XSHUT address assignment (MCP23017 GPB0-GPB4 -> 0x30-0x34)...\r\n");
        uint8_t n = hal::sensors::tof::begin();
        uint8_t cid = 0;
        bool colorOk = hal::sensors::color::begin(&cid);
        Console.printf("XSHUT done: %u/%u VL53L0X active (GPB mask=0x%02X) | TCS34725 (0x%02X): %s (ID=0x%02X)\r\n",
                      n, TOF_COUNT, hal::ui::xshutMask(),
                      I2C_ADDR_TCS34725, colorOk ? "OK" : "FAIL", cid);
    }
    i2c::scanPrint();
}

void cmdUi() {
    if (!hal::ui::present()) {
        Console.printf("ERR: MCP23017 (0x%02X) not detected; check wiring or run i2cscan\r\n", I2C_ADDR_MCP23017);
        return;
    }

    // Drain any stale edges before entering live UI test
    for (uint8_t b = 0; b < 4; ++b) {
        (void)hal::ui::takePressEdge(b);
    }

    static constexpr const char* kNames[4] = {"START", "CAL", "LIMIT", "MODE"};
    bool prevState[4] = {
        hal::ui::pressed(MCP_BIT_START),
        hal::ui::pressed(MCP_BIT_CAL),
        hal::ui::pressed(MCP_BIT_LIMIT),
        hal::ui::pressed(MCP_BIT_MODE)
    };
    uint8_t prevRaw = hal::ui::rawGpioA();
    bool first = true;

    Console.printf("UI live test: START->Green LED, CAL->Blue LED, LIMIT->Both LEDs, MODE->Beep\r\n");
    stream(20, [&]() {
        bool cur[4] = {
            hal::ui::pressed(MCP_BIT_START),
            hal::ui::pressed(MCP_BIT_CAL),
            hal::ui::pressed(MCP_BIT_LIMIT),
            hal::ui::pressed(MCP_BIT_MODE)
        };
        uint8_t raw = hal::ui::rawGpioA();

        // Live LED mirror
        bool greenOn = cur[MCP_BIT_START] || cur[MCP_BIT_LIMIT];
        bool blueOn  = cur[MCP_BIT_CAL]   || cur[MCP_BIT_LIMIT];
        hal::ui::setLed(MCP_BIT_LED_GREEN, greenOn);
        hal::ui::setLed(MCP_BIT_LED_BLUE,  blueOn);

        if (hal::ui::takePressEdge(MCP_BIT_MODE)) {
            hal::ui::beep(60, 0, 1);
        }

        bool changed = first || (raw != prevRaw);
        for (uint8_t i = 0; i < 4; ++i) {
            if (cur[i] != prevState[i]) {
                changed = true;
                if (!first) {
                    Console.printf("  EVENT: %s %s\r\n", kNames[i], cur[i] ? "pressed" : "released");
                }
                prevState[i] = cur[i];
            }
        }

        if (changed) {
            first = false;
            prevRaw = raw;
            Console.printf("GPIOA=0x%02X | START=%d CAL=%d LIMIT=%d MODE=%d\r\n",
                          raw, cur[0] ? 1 : 0, cur[1] ? 1 : 0, cur[2] ? 1 : 0, cur[3] ? 1 : 0);
        }
    });

    hal::ui::setLed(MCP_BIT_LED_GREEN, false);
    hal::ui::setLed(MCP_BIT_LED_BLUE, false);
}

void cmdLed(int argc, char* argv[]) {
    if (argc < 3) {
        Console.printf("Usage: led <green|blue> <on|off>\r\n");
        return;
    }
    if (!hal::ui::present()) {
        Console.printf("ERR: MCP23017 not present\r\n");
        return;
    }

    uint8_t bit = 0xFF;
    if (eqIgnoreCase(argv[1], "green")) {
        bit = MCP_BIT_LED_GREEN;
    } else if (eqIgnoreCase(argv[1], "blue")) {
        bit = MCP_BIT_LED_BLUE;
    } else {
        Console.printf("ERR: specify green or blue\r\n");
        return;
    }

    bool on = false;
    if (eqIgnoreCase(argv[2], "on") || strcmp(argv[2], "1") == 0) {
        on = true;
    } else if (eqIgnoreCase(argv[2], "off") || strcmp(argv[2], "0") == 0) {
        on = false;
    } else {
        Console.printf("ERR: specify on or off\r\n");
        return;
    }

    hal::ui::setLed(bit, on);
    Console.printf("LED %s -> %s\r\n", argv[1], on ? "ON" : "OFF");
}

void cmdBuzz(int argc, char* argv[]) {
    if (!hal::ui::present()) {
        Console.printf("ERR: MCP23017 not present\r\n");
        return;
    }
    long ms = 200;
    long count = 1;
    if (argc >= 2 && !parseLong(argv[1], ms)) {
        Console.printf("ERR: invalid ms\r\n");
        return;
    }
    if (argc >= 3 && !parseLong(argv[2], count)) {
        Console.printf("ERR: invalid count\r\n");
        return;
    }
    if (ms < 10) ms = 10;
    if (ms > 2000) ms = 2000;
    if (count < 1) count = 1;
    if (count > 10) count = 10;

    hal::ui::beep(static_cast<uint16_t>(ms), static_cast<uint16_t>(ms), static_cast<uint8_t>(count));
    Console.printf("Buzz: %ld ms x %ld\r\n", ms, count);
}

void printBattOnce() {
    float mv = hal::ui::battAdcMv();
    float v = (mv / 1000.0f) * cfg::BATT_DIVIDER_RATIO * cfg::BATT_CAL_FACTOR;
    bool low = v < cfg::BATT_LOW_V;
    Console.printf("BATT: ADC=%.1f mV | Pack=%.2f V | %s%s\r\n",
                  mv, v, low ? "LOW" : "OK",
                  (v < 5.0f) ? " (battery switch off / USB only?)" : "");
}

void cmdBatt(int argc, char* argv[]) {
    if (argc >= 2 && eqIgnoreCase(argv[1], "stream")) {
        stream(500, []() { printBattOnce(); });
    } else {
        printBattOnce();
    }
}

void cmdServo(hal::gripper::Servo srv, int argc, char* argv[]) {
    const bool isGrip = (srv == hal::gripper::Servo::Grip);
    const char* name = isGrip ? "grip" : "lift";

    if (argc == 1) {
        Console.printf("%s: pin=GPIO%u attached=%s angle=%.1f deg target=%.1f deg speed=%.1f deg/s moving=%s",
                      name,
                      hal::gripper::pinOf(srv),
                      hal::gripper::isAttached(srv) ? "yes" : "no",
                      hal::gripper::angle(srv),
                      hal::gripper::targetAngle(srv),
                      hal::gripper::slewSpeed(srv),
                      hal::gripper::isMoving(srv) ? "yes" : "no");
        if (isGrip) {
            Console.printf(" | limit(GPA2)=%s", hal::ui::limitPressed() ? "PRESSED" : "open");
        }
        Console.printf("\r\n");
        return;
    }

    if (eqIgnoreCase(argv[1], "off")) {
        hal::gripper::detach(srv);
        Console.printf("%s detached (GPIO%u LOW)\r\n", name, hal::gripper::pinOf(srv));
        return;
    }

    if (eqIgnoreCase(argv[1], "us")) {
        float us = 0.0f;
        if (argc < 3 || !parseFloat(argv[2], us)) {
            Console.printf("Usage: %s us <500..2500>\r\n", name);
            return;
        }
        hal::gripper::writeUs(srv, us);
        Console.printf("%s -> %.1f us (%.2f deg)\r\n", name, us, hal::gripper::angle(srv));
        return;
    }

    float targetDeg = 0.0f;
    bool ok = false;
    if (isGrip) {
        if (eqIgnoreCase(argv[1], "open"))      { targetDeg = cfg::GRIP_OPEN;       ok = true; }
        else if (eqIgnoreCase(argv[1], "cube")) { targetDeg = cfg::GRIP_CLOSE_CUBE; ok = true; }
        else if (eqIgnoreCase(argv[1], "cyl"))  { targetDeg = cfg::GRIP_CLOSE_CYL;  ok = true; }
    } else {
        if (eqIgnoreCase(argv[1], "pickup"))     { targetDeg = cfg::LIFT_PICKUP; ok = true; }
        else if (eqIgnoreCase(argv[1], "carry")) { targetDeg = cfg::LIFT_CARRY;  ok = true; }
        else if (eqIgnoreCase(argv[1], "stow"))  { targetDeg = cfg::LIFT_STOWED; ok = true; }
    }

    if (!ok) {
        ok = parseFloat(argv[1], targetDeg);
    }

    if (!ok) {
        if (isGrip) {
            Console.printf("Usage: grip [deg|open|cube|cyl|off|us N] [deg_per_sec]\r\n");
        } else {
            Console.printf("Usage: lift [deg|pickup|carry|stow|off|us N] [deg_per_sec]\r\n");
        }
        return;
    }

    float speedOverride = 0.0f;
    if (argc >= 3) {
        if (!parseFloat(argv[2], speedOverride) || speedOverride <= 0.0f) {
            Console.printf("ERR: invalid deg_per_sec (must be > 0)\r\n");
            return;
        }
    }

    hal::gripper::moveTo(srv, targetDeg, speedOverride);
    Console.printf("%s -> target %.1f deg (cur %.1f deg, speed %.1f deg/s)\r\n",
                  name,
                  hal::gripper::targetAngle(srv),
                  hal::gripper::angle(srv),
                  hal::gripper::slewSpeed(srv));
}

void cmdMotor(int argc, char* argv[]) {
    if (argc < 3) {
        Console.printf("Usage: motor <L%%> <R%%> [ms]\r\n");
        return;
    }
    long lPct = 0, rPct = 0;
    long durMs = static_cast<long>(cfg::MOTOR_TEST_DEFAULT_MS);
    if (!parseLong(argv[1], lPct) || !parseLong(argv[2], rPct)) {
        Console.printf("ERR: L%% and R%% must be integers (-100..100)\r\n");
        return;
    }
    if (argc >= 4 && !parseLong(argv[3], durMs)) {
        Console.printf("ERR: invalid ms\r\n");
        return;
    }

    if (lPct < -100) lPct = -100;
    if (lPct > 100)  lPct = 100;
    if (rPct < -100) rPct = -100;
    if (rPct > 100)  rPct = 100;
    if (durMs < 1) durMs = 1;
    if (durMs > static_cast<long>(cfg::MOTOR_TEST_MAX_MS)) {
        durMs = static_cast<long>(cfg::MOTOR_TEST_MAX_MS);
    }

    int16_t lDuty = static_cast<int16_t>((lPct * cfg::MOTOR_PWM_MAX) / 100L);
    int16_t rDuty = static_cast<int16_t>((rPct * cfg::MOTOR_PWM_MAX) / 100L);

    hal::drive::encReset();
    uint32_t startMs = millis();
    hal::drive::setMotors(lDuty, rDuty, static_cast<uint32_t>(durMs));

    Console.printf("Motor L=%ld%% (%d) R=%ld%% (%d) for %ld ms (press any key to stop)...\r\n",
                  lPct, lDuty, rPct, rDuty, durMs);
    drainSerial();

    bool aborted = false;
    while (hal::drive::isActive()) {
        service();
        if (Console.available() > 0) {
            hal::drive::stop();
            delay(5);
            drainSerial();
            aborted = true;
            break;
        }
        delay(1);
    }

    uint32_t elapsed = millis() - startMs;
    Console.printf("Motor %s after %lu ms | dEnc L=%ld R=%ld\r\n",
                  aborted ? "STOPPED" : "done",
                  static_cast<unsigned long>(elapsed),
                  static_cast<long>(hal::drive::encLeft()),
                  static_cast<long>(hal::drive::encRight()));
}

void cmdStop() {
    hal::drive::stop();
    hal::gripper::detach(hal::gripper::Servo::Grip);
    hal::gripper::detach(hal::gripper::Servo::Lift);
    Console.printf("STOP: motors off (STBY LOW), grip & lift servos detached.\r\n");
}

void cmdEnc(int argc, char* argv[]) {
    if (argc >= 2 && eqIgnoreCase(argv[1], "reset")) {
        hal::drive::encReset();
        Console.printf("Encoders reset to 0.\r\n");
        return;
    }

    Console.printf("Turn left/right wheels by hand to verify encoder counts and signs.\r\n");
    int32_t prevL = hal::drive::encLeft();
    int32_t prevR = hal::drive::encRight();
    uint32_t prevMs = millis();

    stream(100, [&]() {
        uint32_t now = millis();
        int32_t curL = hal::drive::encLeft();
        int32_t curR = hal::drive::encRight();
        uint32_t dtMs = now - prevMs;
        float dt = (dtMs > 0) ? (static_cast<float>(dtMs) / 1000.0f) : 0.1f;
        float cpsL = static_cast<float>(curL - prevL) / dt;
        float cpsR = static_cast<float>(curR - prevR) / dt;
        prevL = curL;
        prevR = curR;
        prevMs = now;

        Console.printf("ENC L=%7ld (%7.1f c/s) | R=%7ld (%7.1f c/s)\r\n",
                      static_cast<long>(curL), cpsL,
                      static_cast<long>(curR), cpsR);
    });
}

void cmdLine(int argc, char* argv[]) {
    if (argc >= 2 && eqIgnoreCase(argv[1], "adc")) {
        stream(100, []() {
            uint16_t raw[LINE_COUNT] = {};
            hal::sensors::line::readRaw(raw);
            bool detected = false;
            int16_t pos = hal::sensors::line::position(raw, &detected);

            Console.printf("ADC:");
            for (uint8_t i = 0; i < LINE_COUNT; ++i) {
                Console.printf(" %4u", raw[i]);
            }
            Console.printf(" | pos=%+5d det=%d\r\n", pos, detected ? 1 : 0);
        });
        return;
    }

    Console.printf("Calibrated Line State (%s, white~%u black~%u; slide black line LEFT -> pos must be NEGATIVE)\r\n",
                   cfg::LINE_USE_RC_MODE ? "QTR-8RC fast-us" : "QTR-8A ADC",
                   cal::lineMin(3), cal::lineMax(3));
    stream(100, []() {
        hal::sensors::line::State st = hal::sensors::line::readState();
        Console.printf("RAW:");
        for (uint8_t i = 0; i < LINE_COUNT; ++i) {
            Console.printf(" %4u", st.raw[i]);
        }
        Console.printf(" | N:");
        for (uint8_t i = 0; i < LINE_COUNT; ++i) {
            uint8_t d = static_cast<uint8_t>((static_cast<uint32_t>(st.norm[i]) * 9UL + 500UL) / 1000UL);
            Console.printf("%u", d);
        }
        Console.printf(" | pos=%+5d det=%d blk=%u %s%s%s\r\n",
                       st.pos, st.onLine ? 1 : 0, st.blackCount,
                       st.atCross ? "CROSS " : "",
                       st.leftBranch ? "L " : "",
                       st.rightBranch ? "R" : "");
    });
}

void cmdImu(int argc, char* argv[]) {
    if (argc >= 2 && eqIgnoreCase(argv[1], "cal")) {
        if (!hal::sensors::imu::present()) {
            uint8_t who = 0;
            if (!hal::sensors::imu::begin(&who)) {
                Console.printf("ERR: IMU init failed (WHO_AM_I=0x%02X)\r\n", who);
                return;
            }
        }
        Console.printf("Calibrating gyro bias (%u samples, keep robot still)...\r\n",
                      cfg::GYRO_BIAS_SAMPLES);
        float bx = 0.0f, by = 0.0f, bz = 0.0f;
        if (!hal::sensors::imu::calibrateGyroBias(&bx, &by, &bz)) {
            Console.printf("ERR: gyro bias calibration failed\r\n");
            return;
        }
        Console.printf("Gyro bias (LSB): X=%.2f Y=%.2f Z=%.2f | (dps): X=%.3f Y=%.3f Z=%.3f\r\n",
                      bx, by, bz,
                      bx / cfg::IMU_GYRO_LSB_PER_DPS,
                      by / cfg::IMU_GYRO_LSB_PER_DPS,
                      bz / cfg::IMU_GYRO_LSB_PER_DPS);
        return;
    }

    if (argc >= 2 && eqIgnoreCase(argv[1], "yaw")) {
        if (!hal::sensors::imu::present()) {
            uint8_t who = 0;
            if (!hal::sensors::imu::begin(&who)) {
                Console.printf("ERR: IMU init failed (WHO_AM_I=0x%02X)\r\n", who);
                return;
            }
        }
        Console.printf("Rotate robot exactly 90 deg / 360 deg to check GYRO_Z_SCALE (currently %.4f)\r\n",
                      cfg::GYRO_Z_SCALE);
        Console.printf("(press Enter to stop)\r\n");
        drainSerial();

        hal::sensors::imu::resetYaw();
        uint32_t lastIntegMs = millis();
        uint32_t lastPrintMs = millis();

        while (true) {
            service();
            uint32_t now = millis();
            if (now - lastIntegMs >= 5UL) {
                lastIntegMs = now;
                (void)hal::sensors::imu::updateYaw();
            }
            if (now - lastPrintMs >= 100UL) {
                lastPrintMs = now;
                Console.printf("YAW = %+8.2f deg\r\n", hal::sensors::imu::yawDeg());
            }
            if (Console.available() > 0) {
                delay(5);
                drainSerial();
                break;
            }
            delay(1);
        }
        Console.printf("--- stopped ---\r\n");
        return;
    }

    uint8_t who = 0;
    bool ok = hal::sensors::imu::begin(&who);
    Console.printf("IMU WHO_AM_I=0x%02X (%s)\r\n", who, ok ? "ACCEPTED" : "REJECTED");
    if (!ok) {
        return;
    }

    stream(100, []() {
        int16_t a[3] = {};
        int16_t g[3] = {};
        int16_t tempRaw = 0;
        if (!hal::sensors::imu::readRaw(a, g, &tempRaw)) {
            Console.printf("IMU: read error\r\n");
            return;
        }
        float ax = static_cast<float>(a[0]) / cfg::IMU_ACCEL_LSB_PER_G;
        float ay = static_cast<float>(a[1]) / cfg::IMU_ACCEL_LSB_PER_G;
        float az = static_cast<float>(a[2]) / cfg::IMU_ACCEL_LSB_PER_G;
        float gx = static_cast<float>(g[0]) / cfg::IMU_GYRO_LSB_PER_DPS;
        float gy = static_cast<float>(g[1]) / cfg::IMU_GYRO_LSB_PER_DPS;
        float gz = static_cast<float>(g[2]) / cfg::IMU_GYRO_LSB_PER_DPS;
        float tempC = (static_cast<float>(tempRaw) / 340.0f) + 36.53f;

        Console.printf("A(g): %+6.2f %+6.2f %+6.2f | G(dps): %+7.2f %+7.2f %+7.2f | T=%5.1f C\r\n",
                      ax, ay, az, gx, gy, gz, tempC);
    });
}

void cmdTof(int argc, char* argv[]) {
    if (hal::sensors::tof::countPresent() == 0) {
        uint8_t n = hal::sensors::tof::begin();
        (void)hal::sensors::color::begin();
        Console.printf("ToF XSHUT re-init: %u/%u sensors detected (0x30-0x34)\r\n", n, TOF_COUNT);
    }

    int singleIdx = -1;
    if (argc >= 2) {
        long idx = 0;
        if (!parseLong(argv[1], idx) || idx < 0 || idx >= TOF_COUNT) {
            Console.printf("Usage: tof [0-4]\r\n");
            return;
        }
        singleIdx = static_cast<int>(idx);
    }

    stream(100, [singleIdx]() {
        if (singleIdx >= 0) {
            uint8_t idx = static_cast<uint8_t>(singleIdx);
            if (!hal::sensors::tof::present(idx)) {
                Console.printf("ToF%u %s (0x%02X): -- (absent)\r\n", idx, TOF_NAMES[idx], I2C_ADDR_TOF[idx]);
                return;
            }
            int16_t mm = hal::sensors::tof::readMm(idx);
            if (mm < 0) {
                Console.printf("ToF%u %s (0x%02X): TIMEOUT\r\n", idx, TOF_NAMES[idx], I2C_ADDR_TOF[idx]);
            } else if (mm >= 8190) {
                Console.printf("ToF%u %s (0x%02X): >8190 mm (OOR)\r\n", idx, TOF_NAMES[idx], I2C_ADDR_TOF[idx]);
            } else {
                Console.printf("ToF%u %s (0x%02X): %4d mm\r\n", idx, TOF_NAMES[idx], I2C_ADDR_TOF[idx], mm);
            }
            return;
        }

        Console.printf("TOF:");
        for (uint8_t idx = 0; idx < TOF_COUNT; ++idx) {
            if (!hal::sensors::tof::present(idx)) {
                Console.printf("  %s:--", TOF_NAMES[idx]);
            } else {
                int16_t mm = hal::sensors::tof::readMm(idx);
                if (mm < 0) {
                    Console.printf("  %s:TO", TOF_NAMES[idx]);
                } else if (mm >= 8190) {
                    Console.printf("  %s:OOR", TOF_NAMES[idx]);
                } else {
                    Console.printf("  %s:%4d", TOF_NAMES[idx], mm);
                }
            }
        }
        Console.printf(" mm\r\n");
    });
}

void cmdColor() {
    uint8_t id = 0;
    bool ok = hal::sensors::color::begin(&id);
    Console.printf("TCS34725 (0x%02X) ID=0x%02X (%s)\r\n",
                  I2C_ADDR_TCS34725, id, ok ? "ACCEPTED" : "REJECTED");
    if (!ok) {
        return;
    }

    stream(150, []() {
        uint16_t c = 0, r = 0, g = 0, b = 0;
        if (!hal::sensors::color::read(c, r, g, b)) {
            Console.printf("COLOR: read error\r\n");
            return;
        }
        uint32_t sum = static_cast<uint32_t>(r) + static_cast<uint32_t>(g) + static_cast<uint32_t>(b);
        float rn = (sum > 0) ? (static_cast<float>(r) / static_cast<float>(sum)) : 0.0f;
        float gn = (sum > 0) ? (static_cast<float>(g) / static_cast<float>(sum)) : 0.0f;
        float bn = (sum > 0) ? (static_cast<float>(b) / static_cast<float>(sum)) : 0.0f;
        float rw = static_cast<float>(r) / cal::whiteR();
        float gw = static_cast<float>(g) / cal::whiteG();
        float bw = static_cast<float>(b) / cal::whiteB();
        float ws = rw + gw + bw;
        float rwb = (ws > 0.0f) ? (rw / ws) : 0.0f;
        float gwb = (ws > 0.0f) ? (gw / ws) : 0.0f;
        float bwb = (ws > 0.0f) ? (bw / ws) : 0.0f;
        const char* cls = hal::sensors::color::classify(c, r, g, b);

        Console.printf("C=%5u R=%5u G=%5u B=%5u | raw=%.2f,%.2f,%.2f wb=%.2f,%.2f,%.2f | class=%s\r\n",
                      c, r, g, b, rn, gn, bn, rwb, gwb, bwb, cls);
    });
}

void cmdDiag() {
    uint8_t pass = 0, warn = 0, fail = 0;

    auto printRow = [&](const char* item, const char* status, const char* detail) {
        if (strcmp(status, "PASS") == 0) ++pass;
        else if (strcmp(status, "WARN") == 0) ++warn;
        else ++fail;
        Console.printf("  %-18s [%-4s] %s\r\n", item, status, detail);
    };

    char buf[80];
    Console.printf("\r\n=== Non-Moving Hardware Self-Test ===\r\n");

    // 1. MCP23017
    bool mcpAck = i2c::probe(I2C_ADDR_MCP23017);
    snprintf(buf, sizeof(buf), "0x%02X %s", I2C_ADDR_MCP23017, mcpAck ? "ACK" : "no response");
    printRow("MCP23017 UI+XSHUT", mcpAck ? "PASS" : "FAIL", buf);

    // 2. MPU6050 IMU (Wire1: GPIO19/20)
    uint8_t who = 0;
    bool imuOk = hal::sensors::imu::begin(&who);
    snprintf(buf, sizeof(buf), "Wire1 0x%02X WHO_AM_I=0x%02X (accept 0x68/0x75)", I2C_ADDR_MPU6050, who);
    printRow("MPU6050 IMU", imuOk ? "PASS" : "FAIL", buf);

    // 3. 5x VL53L0X ToF via MCP23017 GPB0..GPB4 XSHUT -> 0x30..0x34
    (void)hal::sensors::tof::begin();
    for (uint8_t idx = 0; idx < TOF_COUNT; ++idx) {
        char label[24];
        snprintf(label, sizeof(label), "ToF%u %s (0x%02X)", idx, TOF_NAMES[idx], I2C_ADDR_TOF[idx]);
        if (!hal::sensors::tof::present(idx)) {
            printRow(label, "FAIL", "init failed / absent");
        } else {
            int16_t mm = hal::sensors::tof::readMm(idx);
            if (mm < 0) {
                printRow(label, "FAIL", "init OK, read timeout");
            } else {
                snprintf(buf, sizeof(buf), "%d mm", mm);
                printRow(label, "PASS", buf);
            }
        }
    }

    // 4. TCS34725 Color directly on main bus (0x29), initialized AFTER ToF XSHUT sequence
    uint8_t cid = 0;
    bool colorOk = hal::sensors::color::begin(&cid);
    snprintf(buf, sizeof(buf), "0x%02X ID=0x%02X (accept 0x44/0x4D)", I2C_ADDR_TCS34725, cid);
    printRow("TCS34725 Color", colorOk ? "PASS" : "FAIL", buf);

    // 6. Battery voltage
    float battV = hal::ui::battVolts();
    bool battOk = battV >= cfg::BATT_LOW_V;
    snprintf(buf, sizeof(buf), "%.2f V (threshold %.1f V)%s",
             battV, cfg::BATT_LOW_V, (battV < 5.0f) ? " [USB only?]" : "");
    printRow("Battery (GPIO9)", battOk ? "PASS" : "WARN", buf);

    // 7. Line ADC sanity
    uint16_t raw[LINE_COUNT] = {};
    hal::sensors::line::readRaw(raw);
    bool allZero = true;
    bool allMax = true;
    uint16_t minV = 4095, maxV = 0;
    for (uint8_t i = 0; i < LINE_COUNT; ++i) {
        if (raw[i] != 0) allZero = false;
        if (raw[i] != 4095) allMax = false;
        if (raw[i] < minV) minV = raw[i];
        if (raw[i] > maxV) maxV = raw[i];
    }
    bool lineOk = !(allZero || allMax);
    snprintf(buf, sizeof(buf), "min=%u max=%u%s",
             minV, maxV,
             allZero ? " (all 0 - unpowered?)" : (allMax ? " (all 4095 - saturated?)" : ""));
    printRow("Line Array (8ch)", lineOk ? "PASS" : "WARN", buf);

    Console.printf("Summary: PASS=%u  WARN=%u  FAIL=%u\r\n", pass, warn, fail);
}

void cmdMode(int argc, char* argv[]) {
    if (argc < 2) {
        Console.printf("Current MODE: %s (%s RGB) | Usage: mode [full|s1|s2|s3]\r\n",
                      comp::modeName(comp::mode()), comp::modeColorName(comp::mode()));
        return;
    }
    if (eqIgnoreCase(argv[1], "full"))      { comp::setMode(comp::Mode::Full); }
    else if (eqIgnoreCase(argv[1], "s1"))   { comp::setMode(comp::Mode::S1); }
    else if (eqIgnoreCase(argv[1], "s2"))   { comp::setMode(comp::Mode::S2); }
    else if (eqIgnoreCase(argv[1], "s3"))   { comp::setMode(comp::Mode::S3); }
    else {
        Console.printf("ERR: specify full, s1, s2, or s3\r\n");
    }
}

void cmdCal(int argc, char* argv[]) {
    if (argc >= 2 && eqIgnoreCase(argv[1], "reset")) {
        cal::resetDefaults();
        return;
    }
    cal::runQuickCal();
    comp::showIdleRgb();
}

void cmdClues(int argc, char* argv[]) {
    if (argc == 1) {
        cal::printStatus();
        cal::printSection3Plan(cal::clues());
        return;
    }
    if (argc == 2 && eqIgnoreCase(argv[1], "clear")) {
        cal::clearClues();
        return;
    }
    if (argc >= 5) {
        long b = 0, g = 0, r = 0, l = 0;
        if (!parseLong(argv[1], b) || !parseLong(argv[2], g) ||
            !parseLong(argv[3], r) || !parseLong(argv[4], l) ||
            b < 0 || b > 9 || g < 0 || g > 9 || r < 0 || r > 9 || l < 0 || l > 9) {
            Console.printf("ERR: clues must be integers 0..9 (Usage: clues <B> <G> <R> <L>)\r\n");
            return;
        }
        cal::saveClues(static_cast<uint8_t>(b), static_cast<uint8_t>(g),
                       static_cast<uint8_t>(r), static_cast<uint8_t>(l));
        return;
    }
    Console.printf("Usage: clues [B G R L | clear]\r\n");
}

void cmdPickTest(int argc, char* argv[]) {
    if (argc < 2) {
        Console.printf("Usage: picktest <cube|cyl> [dist_mm]  (default dist=360 mm; 0 = stationary grip test)\r\n");
        return;
    }
    bool isCyl = false;
    if (eqIgnoreCase(argv[1], "cyl") || eqIgnoreCase(argv[1], "cylinder") || eqIgnoreCase(argv[1], "blue")) {
        isCyl = true;
    } else if (eqIgnoreCase(argv[1], "cube") || eqIgnoreCase(argv[1], "green")) {
        isCyl = false;
    } else {
        Console.printf("ERR: specify 'cube' or 'cyl'\r\n");
        return;
    }

    float distMm = cfg::S3_PICKUP_OFFSET_X_MM;  // 360 mm (exact S3 centerline -> pickup center distance)
    if (argc >= 3) {
        if (!parseFloat(argv[2], distMm) || distMm < 0.0f || distMm > 600.0f) {
            Console.printf("ERR: dist_mm must be 0..600\r\n");
            return;
        }
    }
    section3::requestStartPickupTest(isCyl, distMm);
}

void cmdS3Mode(int argc, char* argv[]) {
    if (argc < 2) {
        Console.printf("Section 3 Mode: %s | Usage: s3mode [line|enc]\r\n",
                       section3::useLine() ? "LINE (hybrid line+gyro)" : "ENC (pure encoder+gyro+ToF)");
        return;
    }
    if (eqIgnoreCase(argv[1], "line")) {
        section3::setUseLine(true);
    } else if (eqIgnoreCase(argv[1], "enc")) {
        section3::setUseLine(false);
    } else {
        Console.printf("ERR: specify 'line' or 'enc'\r\n");
    }
}

void cmdWifi(int argc, char* argv[]) {
    if (argc >= 2) {
        if (eqIgnoreCase(argv[1], "on")) {
            wifi_serial::begin();
            return;
        }
        if (eqIgnoreCase(argv[1], "off")) {
            wifi_serial::stop();
            return;
        }
        if (!eqIgnoreCase(argv[1], "status")) {
            Console.printf("Usage: wifi [on|off|status]\r\n");
            return;
        }
    }
    if (wifi_serial::enabled()) {
        Console.printf("WiFi Debug: ON | SSID='%s' PASS='%s' | Web: http://%s | TCP: %s:%u | Clients=%u TCP=%s\r\n",
                       cfg::WIFI_AP_SSID, cfg::WIFI_AP_PASS,
                       wifi_serial::ipAddress(), wifi_serial::ipAddress(), cfg::WIFI_TCP_PORT,
                       wifi_serial::stationCount(),
                       wifi_serial::tcpConnected() ? "connected" : "idle");
    } else {
        Console.printf("WiFi Debug: OFF (type 'wifi on' to enable)\r\n");
    }
}

void dispatchLine(char* line) {
    char* argv[kMaxTokens] = {};
    int argc = 0;

    char* p = line;
    while (*p != '\0' && argc < static_cast<int>(kMaxTokens)) {
        while (*p == ' ' || *p == '\t') {
            ++p;
        }
        if (*p == '\0') {
            break;
        }
        argv[argc++] = p;
        while (*p != '\0' && *p != ' ' && *p != '\t') {
            ++p;
        }
        if (*p != '\0') {
            *p = '\0';
            ++p;
        }
    }

    if (argc == 0) {
        return;
    }

    // Lowercase command token
    for (char* c = argv[0]; *c != '\0'; ++c) {
        *c = static_cast<char>(tolower(static_cast<unsigned char>(*c)));
    }

    const char* cmd = argv[0];
    if (strcmp(cmd, "help") == 0)         { printHelp(); }
    else if (strcmp(cmd, "rgb") == 0)     { cmdRgb(argc, argv); }
    else if (strcmp(cmd, "i2cscan") == 0) { cmdI2cScan(argc, argv); }
    else if (strcmp(cmd, "ui") == 0)      { cmdUi(); }
    else if (strcmp(cmd, "led") == 0)     { cmdLed(argc, argv); }
    else if (strcmp(cmd, "buzz") == 0)    { cmdBuzz(argc, argv); }
    else if (strcmp(cmd, "batt") == 0)    { cmdBatt(argc, argv); }
    else if (strcmp(cmd, "grip") == 0)    { cmdServo(hal::gripper::Servo::Grip, argc, argv); }
    else if (strcmp(cmd, "lift") == 0)    { cmdServo(hal::gripper::Servo::Lift, argc, argv); }
    else if (strcmp(cmd, "motor") == 0)   { cmdMotor(argc, argv); }
    else if (strcmp(cmd, "stop") == 0)    { cmdStop(); }
    else if (strcmp(cmd, "enc") == 0)     { cmdEnc(argc, argv); }
    else if (strcmp(cmd, "line") == 0)    { cmdLine(argc, argv); }
    else if (strcmp(cmd, "linecal") == 0) { cal::calibrateLine(5000); comp::showIdleRgb(); }
    else if (strcmp(cmd, "imu") == 0)     { cmdImu(argc, argv); }
    else if (strcmp(cmd, "tof") == 0)     { cmdTof(argc, argv); }
    else if (strcmp(cmd, "color") == 0)   { cmdColor(); }
    else if (strcmp(cmd, "diag") == 0)    { cmdDiag(); }
    else if (strcmp(cmd, "mode") == 0)    { cmdMode(argc, argv); }
    else if (strcmp(cmd, "cal") == 0)     { cmdCal(argc, argv); }
    else if (strcmp(cmd, "run1") == 0)    { section1::requestStart(); }
    else if (strcmp(cmd, "s1map") == 0)   { section1::printMap(); }
    else if (strcmp(cmd, "run2") == 0)    { section2::requestStartStandalone(); }
    else if (strcmp(cmd, "s2map") == 0)   { section2::printMap(); }
    else if (strcmp(cmd, "run3") == 0)    { section3::requestStartStandalone(argc >= 2 && eqIgnoreCase(argv[1], "cross")); }
    else if (strcmp(cmd, "picktest") == 0){ cmdPickTest(argc, argv); }
    else if (strcmp(cmd, "s3plan") == 0)  { section3::printPlan(); }
    else if (strcmp(cmd, "s3mode") == 0)  { cmdS3Mode(argc, argv); }
    else if (strcmp(cmd, "clues") == 0)   { cmdClues(argc, argv); }
    else if (strcmp(cmd, "wifi") == 0)    { cmdWifi(argc, argv); }
    else if (strcmp(cmd, "s") == 0)       { comp::stopAll("serial"); }
    else {
        Console.printf("ERR unknown, type help\r\n");
    }
}

void printPrompt() {
    Console.printf("> ");
}

}  // namespace

void begin() {
    gLineLen = 0;
    gLastWasCr = false;
    printHelp();
    printPrompt();
}

void service() {
    wifi_serial::update();
    hal::ui::update();
    hal::gripper::update();
    hal::drive::update();
}

void poll() {
    while (Console.available() > 0) {
        int ch = Console.read();
        if (ch < 0) {
            break;
        }
        char c = static_cast<char>(ch);

        if (c == '\n' && gLastWasCr) {
            gLastWasCr = false;
            continue;
        }
        gLastWasCr = (c == '\r');

        if (c == '\r' || c == '\n') {
            Console.printf("\r\n");
            gLineBuf[gLineLen] = '\0';
            dispatchLine(gLineBuf);
            gLineLen = 0;
            printPrompt();
            return;
        }

        if (c == '\b' || c == 0x7F) {
            if (gLineLen > 0) {
                --gLineLen;
                Console.printf("\b \b");
            }
            continue;
        }

        if (isprint(static_cast<unsigned char>(c)) && gLineLen + 1 < kLineBufSize) {
            gLineBuf[gLineLen++] = c;
            Console.printf("%c", c);
        }
    }
}

}  // namespace cli
