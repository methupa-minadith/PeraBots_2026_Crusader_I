#include "hal_sensors.h"

#include <Arduino.h>
#include "wifi_serial.h"
#include <VL53L0X.h>
#include <Wire.h>
#include <soc/gpio_struct.h>

#include "cal_nvs.h"
#include "hal_ui.h"
#include "i2c_bus.h"
#include "pins.h"
#include "robot_settings.h"

namespace hal::sensors {

// ============================================================================
// Line Sensor Array (8-channel QTR-8RC fast direct-register timing or QTR-8A ADC)
// ============================================================================
namespace line {

namespace {

constexpr uint32_t makeLineMask() {
    uint32_t m = 0;
    for (uint8_t i = 0; i < LINE_COUNT; ++i) {
        m |= (1UL << PIN_LINE[i]);
    }
    return m;
}

inline constexpr uint32_t kLinePinMask = makeLineMask();
bool gRcPinsConfigured = false;

void ensureRcPins() {
    if (gRcPinsConfigured) {
        return;
    }
    for (uint8_t i = 0; i < LINE_COUNT; ++i) {
        pinMode(PIN_LINE[i], INPUT);
    }
    gRcPinsConfigured = true;
}

}  // namespace

void begin() {
    if (cfg::LINE_USE_RC_MODE) {
        gRcPinsConfigured = false;
        ensureRcPins();
    } else {
        for (uint8_t i = 0; i < LINE_COUNT; ++i) {
            analogSetPinAttenuation(PIN_LINE[i], ADC_11db);
        }
        gRcPinsConfigured = false;
    }
}

void readRaw(uint16_t out[LINE_COUNT]) {
    gRcPinsConfigured = false;
    for (uint8_t i = 0; i < LINE_COUNT; ++i) {
        out[i] = static_cast<uint16_t>(analogRead(PIN_LINE[i]));
    }
}

void readRcUs(uint16_t outUs[LINE_COUNT], uint16_t timeoutUs) {
    ensureRcPins();
    for (uint8_t i = 0; i < LINE_COUNT; ++i) {
        outUs[i] = timeoutUs;
    }

    // Charge all 8 sensor capacitors HIGH simultaneously (zero pinMode() lag!)
    GPIO.out_w1ts    = kLinePinMask;
    GPIO.enable_w1ts = kLinePinMask;
    delayMicroseconds(15);

    // Release all 8 pins to INPUT in a single cycle (< 0.1 us)
    GPIO.enable_w1tc = kLinePinMask;
    uint32_t startUs   = micros();
    uint32_t stillHigh = kLinePinMask;

    while (stillHigh != 0U) {
        uint32_t elapsed = micros() - startUs;
        if (elapsed >= timeoutUs) {
            break;
        }
        uint32_t cur  = GPIO.in & stillHigh;
        uint32_t fell = stillHigh ^ cur;
        if (fell != 0U) {
            stillHigh = cur;
            for (uint8_t i = 0; i < LINE_COUNT; ++i) {
                if ((fell & (1UL << PIN_LINE[i])) != 0U) {
                    outUs[i] = static_cast<uint16_t>(elapsed);
                }
            }
        }
    }
}

State readState() {
    State s{};
    if (cfg::LINE_USE_RC_MODE) {
        readRcUs(s.raw, cfg::LINE_RC_TIMEOUT_US);
    } else {
        readRaw(s.raw);
    }

    bool black[LINE_COUNT] = {};
    for (uint8_t i = 0; i < LINE_COUNT; ++i) {
        uint8_t dst = cfg::LINE_INVERT_ORDER ? static_cast<uint8_t>((LINE_COUNT - 1U) - i) : i;
        uint16_t lo = cal::lineMin(i);
        uint16_t hi = cal::lineMax(i);

        uint16_t norm = 0;
        if (hi > lo + 80U) {
            uint16_t v = s.raw[i];
            if (v < lo) v = lo;
            if (v > hi) v = hi;
            uint32_t n = (static_cast<uint32_t>(v - lo) * 1000UL) / static_cast<uint32_t>(hi - lo);
            if (!cfg::LINE_BLACK_IS_HIGH) {
                n = 1000UL - n;
            }
            norm = static_cast<uint16_t>(n);
        }
        s.norm[dst] = norm;
        if (norm >= cfg::LINE_BLACK_THRESH_NORM) {
            black[dst] = true;
            ++s.blackCount;
        }
    }

    // Left/right branch detection (3+ sensors on left half [0..3] or right half [4..7])
    uint8_t lCnt = 0, rCnt = 0;
    for (uint8_t i = 0; i < 4; ++i) {
        if (black[i]) ++lCnt;
    }
    for (uint8_t i = 4; i < LINE_COUNT; ++i) {
        if (black[i]) ++rCnt;
    }
    s.leftBranch  = (lCnt >= 3U);
    s.rightBranch = (rCnt >= 3U);
    s.atCross     = (s.blackCount >= cfg::LINE_CROSS_MIN_CH) || (s.leftBranch && s.rightBranch);

    // Pick the largest contiguous black cluster (tie-break: closest to bar center 3.5).
    // Automatically rejects any isolated stuck edge channel (e.g., D8) while tracking the 20 mm line cleanly!
    int bestStart = -1, bestLen = 0;
    float bestCenterDist = 99.0f;
    int runStart = -1;
    for (int i = 0; i <= static_cast<int>(LINE_COUNT); ++i) {
        bool isB = (i < static_cast<int>(LINE_COUNT)) && black[i];
        if (isB && runStart < 0) {
            runStart = i;
        } else if (!isB && runStart >= 0) {
            int len = i - runStart;
            float mid = 0.5f * static_cast<float>(runStart + i - 1);
            float cDist = (mid > 3.5f) ? (mid - 3.5f) : (3.5f - mid);
            if (len > bestLen || (len == bestLen && cDist < bestCenterDist)) {
                bestStart      = runStart;
                bestLen        = len;
                bestCenterDist = cDist;
            }
            runStart = -1;
        }
    }

    if (bestStart >= 0) {
        // Include immediate shoulder neighbors (one channel left/right of cluster) for sub-sensor smoothness
        int loIdx = (bestStart > 0) ? (bestStart - 1) : 0;
        int hiIdx = (bestStart + bestLen < static_cast<int>(LINE_COUNT))
                        ? (bestStart + bestLen)
                        : (static_cast<int>(LINE_COUNT) - 1);
        uint32_t wSum = 0;
        uint32_t sum  = 0;
        for (int i = loIdx; i <= hiIdx; ++i) {
            // Only pull in shoulder if it isn't another separated black spike
            if (i < bestStart || i >= bestStart + bestLen) {
                if (black[i]) continue;
            }
            wSum += static_cast<uint32_t>(s.norm[i]) * (static_cast<uint32_t>(i) * 1000UL);
            sum  += static_cast<uint32_t>(s.norm[i]);
        }
        if (sum >= cfg::LINE_DETECT_SUM_MIN) {
            s.onLine = true;
            s.pos    = static_cast<int16_t>(static_cast<int32_t>(wSum / sum) - 3500);
        }
    }
    return s;
}

int16_t position(const uint16_t raw[LINE_COUNT], bool* detected) {
    uint32_t weightedSum = 0;
    uint32_t sum = 0;

    const uint32_t span = (cfg::LINE_RAW_MAX > cfg::LINE_RAW_MIN)
                              ? static_cast<uint32_t>(cfg::LINE_RAW_MAX - cfg::LINE_RAW_MIN)
                              : 1UL;

    for (uint8_t i = 0; i < LINE_COUNT; ++i) {
        uint16_t v = raw[i];
        if (v < cfg::LINE_RAW_MIN) {
            v = cfg::LINE_RAW_MIN;
        } else if (v > cfg::LINE_RAW_MAX) {
            v = cfg::LINE_RAW_MAX;
        }

        uint32_t norm = (static_cast<uint32_t>(v - cfg::LINE_RAW_MIN) * 1000UL) / span;
        if (!cfg::LINE_BLACK_IS_HIGH) {
            norm = 1000UL - norm;
        }

        weightedSum += norm * (static_cast<uint32_t>(i) * 1000UL);
        sum += norm;
    }

    bool isDetected = (sum >= cfg::LINE_DETECT_SUM_MIN);
    if (detected != nullptr) {
        *detected = isDetected;
    }

    if (sum == 0) {
        return 0;
    }
    int32_t avg = static_cast<int32_t>(weightedSum / sum);  // 0..7000
    return static_cast<int16_t>(avg - 3500);                // -3500..+3500
}

}  // namespace line

// ============================================================================
// IMU (MPU6050 on dedicated Wire1 bus: GPIO19/20, 0x68; accepts WHO_AM_I 0x68 or 0x75)
// ============================================================================
namespace imu {

namespace {

inline constexpr uint8_t REG_CONFIG      = 0x1A;
inline constexpr uint8_t REG_GYRO_CFG    = 0x1B;
inline constexpr uint8_t REG_ACCEL_CFG   = 0x1C;
inline constexpr uint8_t REG_ACCEL_XOUT  = 0x3B;
inline constexpr uint8_t REG_PWR_MGMT_1  = 0x6B;
inline constexpr uint8_t REG_WHO_AM_I    = 0x75;

bool     gPresent   = false;
uint8_t  gWhoAmI    = 0x00;
float    gBiasX     = 0.0f;
float    gBiasY     = 0.0f;
float    gBiasZ     = 0.0f;
float    gYawDeg    = 0.0f;
uint32_t gLastYawUs = 0;

int16_t be16(uint8_t hi, uint8_t lo) {
    return static_cast<int16_t>((static_cast<uint16_t>(hi) << 8) | lo);
}

}  // namespace

bool begin(uint8_t* whoami) {
    gPresent = false;
    gWhoAmI = 0x00;

    if (!i2c::imuBegin()) {
        if (whoami != nullptr) {
            *whoami = 0x00;
        }
        return false;
    }

    uint8_t id = 0x00;
    if (!i2c::imuReadReg(I2C_ADDR_MPU6050, REG_WHO_AM_I, id)) {
        if (whoami != nullptr) {
            *whoami = 0x00;
        }
        return false;
    }

    gWhoAmI = id;
    if (whoami != nullptr) {
        *whoami = id;
    }

    if (id != cfg::IMU_WHOAMI_A && id != cfg::IMU_WHOAMI_B) {
        Console.printf("IMU: unexpected WHO_AM_I=0x%02X (expected 0x%02X or 0x%02X)\r\n",
                      id, cfg::IMU_WHOAMI_A, cfg::IMU_WHOAMI_B);
        return false;
    }

    if (id == cfg::IMU_WHOAMI_B) {
        Console.printf("WHO_AM_I=0x75 (known clone quirk, accepted)\r\n");
    }

    bool ok = true;
    ok = ok && i2c::imuWriteReg(I2C_ADDR_MPU6050, REG_PWR_MGMT_1, 0x01);  // Wake, PLL on gyro X
    delay(50);
    ok = ok && i2c::imuWriteReg(I2C_ADDR_MPU6050, REG_CONFIG,    0x03);   // DLPF ~44 Hz
    ok = ok && i2c::imuWriteReg(I2C_ADDR_MPU6050, REG_GYRO_CFG,  0x08);   // +/-500 dps
    ok = ok && i2c::imuWriteReg(I2C_ADDR_MPU6050, REG_ACCEL_CFG, 0x00);   // +/-2 g

    gPresent = ok;
    gLastYawUs = micros();
    return gPresent;
}

bool present() {
    return gPresent;
}

uint8_t lastWhoAmI() {
    return gWhoAmI;
}

bool readRaw(int16_t a[3], int16_t g[3], int16_t* tempRaw) {
    uint8_t buf[14] = {};
    if (!i2c::imuReadRegs(I2C_ADDR_MPU6050, REG_ACCEL_XOUT, buf, sizeof(buf))) {
        return false;
    }
    a[0] = be16(buf[0], buf[1]);
    a[1] = be16(buf[2], buf[3]);
    a[2] = be16(buf[4], buf[5]);
    if (tempRaw != nullptr) {
        *tempRaw = be16(buf[6], buf[7]);
    }
    g[0] = be16(buf[8], buf[9]);
    g[1] = be16(buf[10], buf[11]);
    g[2] = be16(buf[12], buf[13]);
    return true;
}

bool calibrateGyroBias(float* outBx, float* outBy, float* outBz) {
    if (!gPresent) {
        return false;
    }
    int64_t sumX = 0;
    int64_t sumY = 0;
    int64_t sumZ = 0;
    uint16_t good = 0;

    int16_t a[3] = {};
    int16_t g[3] = {};
    for (uint16_t i = 0; i < cfg::GYRO_BIAS_SAMPLES; ++i) {
        if (readRaw(a, g, nullptr)) {
            sumX += g[0];
            sumY += g[1];
            sumZ += g[2];
            ++good;
        }
        delay(2);
    }

    if (good == 0) {
        return false;
    }

    gBiasX = static_cast<float>(sumX) / static_cast<float>(good);
    gBiasY = static_cast<float>(sumY) / static_cast<float>(good);
    gBiasZ = static_cast<float>(sumZ) / static_cast<float>(good);

    if (outBx != nullptr) *outBx = gBiasX;
    if (outBy != nullptr) *outBy = gBiasY;
    if (outBz != nullptr) *outBz = gBiasZ;
    return true;
}

void setGyroBiasZ(float bz) {
    gBiasZ = bz;
}

void getGyroBias(float& bx, float& by, float& bz) {
    bx = gBiasX;
    by = gBiasY;
    bz = gBiasZ;
}

void resetYaw() {
    gYawDeg = 0.0f;
    gLastYawUs = micros();
}

float updateYaw() {
    uint32_t nowUs = micros();
    uint32_t dtUs = nowUs - gLastYawUs;
    gLastYawUs = nowUs;

    int16_t a[3] = {};
    int16_t g[3] = {};
    if (gPresent && readRaw(a, g, nullptr)) {
        float dt = static_cast<float>(dtUs) * 1e-6f;
        float gzDps = ((static_cast<float>(g[2]) - gBiasZ) / cfg::IMU_GYRO_LSB_PER_DPS) * cfg::GYRO_Z_SCALE;
        if (cfg::INVERT_GYRO_Z) {
            gzDps = -gzDps;
        }
        gYawDeg += gzDps * dt;
    }
    return gYawDeg;
}

float yawDeg() {
    return gYawDeg;
}

}  // namespace imu

// ============================================================================
// ToF Array (5x VL53L0X on main I2C bus; MCP23017 GPB0..GPB4 XSHUT -> 0x30..0x34)
// ============================================================================
namespace tof {

namespace {

VL53L0X gSensors[TOF_COUNT];
bool    gPresent[TOF_COUNT] = {};

}  // namespace

uint8_t begin() {
    for (uint8_t i = 0; i < TOF_COUNT; ++i) {
        gPresent[i] = false;
    }

    // Ensure MCP23017 (0x20) is up so Port B XSHUT lines can be controlled
    if (!hal::ui::present() && !hal::ui::begin()) {
        return 0;
    }

    // Drive GPB0..GPB4 LOW for 10 ms to hold all 5 VL53L0X sensors in shutdown
    // (also cleanly resets them on ESP32 soft reboots)
    if (!hal::ui::setXshutAllLow()) {
        return 0;
    }
    delay(cfg::TOF_XSHUT_DELAY_MS);

    uint8_t found = 0;
    for (uint8_t i = 0; i < TOF_COUNT; ++i) {
        // Wake sensor i while keeping 0..i-1 HIGH so assigned sensors retain addresses
        if (!hal::ui::setXshut(i, true)) {
            continue;
        }
        delay(cfg::TOF_XSHUT_DELAY_MS);

        // Reset object so Pololu driver starts at default address 0x29 on re-init
        gSensors[i] = VL53L0X();
        gSensors[i].setBus(&Wire);
        gSensors[i].setTimeout(cfg::TOF_TIMEOUT_MS);

        // CRITICAL: Move waking VL53L0X off 0x29 BEFORE init() so no read-back
        // collides with TCS34725 permanently residing at 0x29 on the same bus.
        gSensors[i].setAddress(I2C_ADDR_TOF[i]);

        // Verify sensor answers at 0x30+i and VCSEL period registers are valid (non-zero)
        // before calling init() / setMeasurementTimingBudget() to avoid IntegerDivideByZero
        // in Pololu timeoutMicrosecondsToMclks() when a bus glitch returns 0xFF.
        bool ok = i2c::probe(I2C_ADDR_TOF[i]) &&
                  (gSensors[i].getVcselPulsePeriod(VL53L0X::VcselPeriodPreRange) != 0) &&
                  (gSensors[i].getVcselPulsePeriod(VL53L0X::VcselPeriodFinalRange) != 0) &&
                  gSensors[i].init();

        if (ok) {
            uint8_t preVcsel   = gSensors[i].getVcselPulsePeriod(VL53L0X::VcselPeriodPreRange);
            uint8_t finalVcsel = gSensors[i].getVcselPulsePeriod(VL53L0X::VcselPeriodFinalRange);
            if (preVcsel != 0 && finalVcsel != 0 && gSensors[i].last_status == 0) {
                (void)gSensors[i].setMeasurementTimingBudget(cfg::TOF_TIMING_BUDGET_US);
                gSensors[i].startContinuous();
                gPresent[i] = true;
                ++found;
            } else {
                ok = false;
            }
        }

        if (!ok) {
            gPresent[i] = false;
            // Shut down failed/absent slot so it cannot linger on 0x29
            (void)hal::ui::setXshut(i, false);
            Console.printf("[INIT] VL53L0X[%u] (0x%02X): FAIL\r\n", i, I2C_ADDR_TOF[i]);
        }
    }

    return found;
}

int16_t readMm(uint8_t idx) {
    if (idx >= TOF_COUNT || !gPresent[idx]) {
        return -1;
    }

    uint16_t raw = gSensors[idx].readRangeContinuousMillimeters();
    if (gSensors[idx].timeoutOccurred()) {
        return -1;
    }
    if (raw >= 8190U) {
        return 8190;
    }

    if (raw == 0U) {
        return 0;  // Preserve raw zero so callers can reject zero spikes
    }
    int32_t adj = static_cast<int32_t>(raw) + static_cast<int32_t>(cfg::TOF_OFFSET_MM[idx]);
    if (adj < 1) {
        adj = 1;   // Clamp valid close reading to 1 mm so negative offset never looks like a 0-spike
    } else if (adj > 8189) {
        adj = 8189;
    }
    return static_cast<int16_t>(adj);
}

bool poll(uint8_t idx, int16_t& mm) {
    if (idx >= TOF_COUNT || !gPresent[idx]) {
        return false;
    }
    uint8_t st = gSensors[idx].readReg(VL53L0X::RESULT_INTERRUPT_STATUS);
    if (gSensors[idx].last_status != 0 || (st & 0x07U) == 0) {
        return false;
    }
    mm = readMm(idx);
    return mm >= 0;
}

bool present(uint8_t idx) {
    return (idx < TOF_COUNT) ? gPresent[idx] : false;
}

uint8_t countPresent() {
    uint8_t n = 0;
    for (uint8_t i = 0; i < TOF_COUNT; ++i) {
        if (gPresent[i]) {
            ++n;
        }
    }
    return n;
}

}  // namespace tof

// ============================================================================
// Downward Color Sensor (TCS34725 directly on main I2C bus at 0x29)
// Call color::begin() AFTER tof::begin() has moved all VL53L0X off 0x29.
// ============================================================================
namespace color {

namespace {

inline constexpr uint8_t CMD_BIT      = 0x80;
inline constexpr uint8_t CMD_AUTOINC  = 0xA0;
inline constexpr uint8_t REG_ENABLE   = 0x00;
inline constexpr uint8_t REG_ATIME    = 0x01;
inline constexpr uint8_t REG_CONTROL  = 0x0F;
inline constexpr uint8_t REG_ID       = 0x12;
inline constexpr uint8_t REG_CDATAL   = 0x14;

bool    gPresent = false;
uint8_t gId      = 0x00;

uint16_t le16(uint8_t lo, uint8_t hi) {
    return static_cast<uint16_t>(lo | (static_cast<uint16_t>(hi) << 8));
}

}  // namespace

bool begin(uint8_t* id) {
    gPresent = false;
    gId = 0x00;

    uint8_t val = 0x00;
    bool readOk = i2c::readReg(I2C_ADDR_TCS34725, static_cast<uint8_t>(CMD_BIT | REG_ID), val);
    if (!readOk) {
        if (id != nullptr) *id = 0x00;
        return false;
    }

    gId = val;
    if (id != nullptr) *id = val;

    if (val != cfg::TCS_ID_A && val != cfg::TCS_ID_B) {
        return false;
    }

    bool ok = true;
    ok = ok && i2c::writeReg(I2C_ADDR_TCS34725, static_cast<uint8_t>(CMD_BIT | REG_ATIME),   cfg::TCS_ATIME);
    ok = ok && i2c::writeReg(I2C_ADDR_TCS34725, static_cast<uint8_t>(CMD_BIT | REG_CONTROL), cfg::TCS_GAIN);
    ok = ok && i2c::writeReg(I2C_ADDR_TCS34725, static_cast<uint8_t>(CMD_BIT | REG_ENABLE),  0x01);  // PON
    delay(3);
    ok = ok && i2c::writeReg(I2C_ADDR_TCS34725, static_cast<uint8_t>(CMD_BIT | REG_ENABLE),  0x03);  // PON | AEN

    gPresent = ok;
    return gPresent;
}

bool present() {
    return gPresent;
}

uint8_t lastId() {
    return gId;
}

bool read(uint16_t& c, uint16_t& r, uint16_t& g, uint16_t& b) {
    uint8_t buf[8] = {};
    if (!i2c::readRegs(I2C_ADDR_TCS34725, static_cast<uint8_t>(CMD_AUTOINC | REG_CDATAL), buf, sizeof(buf))) {
        return false;
    }
    c = le16(buf[0], buf[1]);
    r = le16(buf[2], buf[3]);
    g = le16(buf[4], buf[5]);
    b = le16(buf[6], buf[7]);
    return true;
}

const char* classify(uint16_t c, uint16_t r, uint16_t g, uint16_t b) {
    if (c < cfg::COLOR_MIN_CLEAR) {
        return "dark";
    }
    // White-balance against calibrated white reference (loaded from NVS / CAL button)
    float rw = static_cast<float>(r) / cal::whiteR();
    float gw = static_cast<float>(g) / cal::whiteG();
    float bw = static_cast<float>(b) / cal::whiteB();
    float sum = rw + gw + bw;
    if (sum <= 0.0f) {
        return "dark";
    }
    float rn = rw / sum;
    float gn = gw / sum;
    float bn = bw / sum;

    if (bn >= cfg::COLOR_BLUE_RATIO && bn > gn + 0.05f && bn > rn + 0.05f) {
        return "blue";
    }
    if (gn >= cfg::COLOR_GREEN_RATIO && gn > rn + 0.08f && gn + 0.03f >= bn) {
        return "green";
    }
    if (rn >= cfg::COLOR_RED_RATIO && rn > gn + 0.10f && rn > bn + 0.10f) {
        return "red";
    }
    if (c >= cfg::COLOR_WHITE_MIN_C) {
        return "white";
    }
    return "other";
}

}  // namespace color

}  // namespace hal::sensors
