#include "hal_gripper.h"

#include <Arduino.h>
#include "wifi_serial.h"
#include <cmath>

#include "pins.h"
#include "robot_settings.h"

namespace hal::gripper {

namespace {

inline constexpr float kMinSlewDegPerSec = 5.0f;
inline constexpr float kMaxSlewDegPerSec = 600.0f;

struct ServoState {
    const char* name;
    uint8_t     pin;
    bool        attached;
    float       currentDeg;
    float       targetDeg;
    float       defaultSlewDegPerSec;
    float       activeSlewDegPerSec;
    uint32_t    lastUpdateMs;
    uint32_t    lastDuty;
    bool        knownPos;
};

ServoState gServos[2] = {
    {"grip", PIN_GRIP, false, cfg::GRIP_OPEN,   cfg::GRIP_OPEN,   cfg::GRIP_SLEW_DEG_PER_SEC, cfg::GRIP_SLEW_DEG_PER_SEC, 0, 0xFFFFFFFFUL, false},
    {"lift", PIN_LIFT, false, cfg::LIFT_STOWED, cfg::LIFT_STOWED, cfg::LIFT_SLEW_DEG_PER_SEC, cfg::LIFT_SLEW_DEG_PER_SEC, 0, 0xFFFFFFFFUL, false},
};

ServoState& stateOf(Servo srv) {
    return gServos[srv == Servo::Grip ? 0 : 1];
}

float clampDeg(float deg) {
    if (deg < 0.0f) {
        return 0.0f;
    }
    if (deg > 180.0f) {
        return 180.0f;
    }
    return deg;
}

float clampUs(float us) {
    const float lo = static_cast<float>(cfg::SERVO_MIN_US);
    const float hi = static_cast<float>(cfg::SERVO_MAX_US);
    if (us < lo) {
        return lo;
    }
    if (us > hi) {
        return hi;
    }
    return us;
}

float degToUsFloat(float deg) {
    const float lo = static_cast<float>(cfg::SERVO_MIN_US);
    const float hi = static_cast<float>(cfg::SERVO_MAX_US);
    return clampUs(lo + (clampDeg(deg) / 180.0f) * (hi - lo));
}

void writePwmUsFloat(ServoState& s, float us) {
    constexpr float kMaxCount = static_cast<float>(1UL << cfg::SERVO_BITS);  // 16384.0f for 14-bit
    float clamped = clampUs(us);
    uint32_t duty = static_cast<uint32_t>(lroundf((clamped / cfg::SERVO_PERIOD_US) * kMaxCount));
    if (duty != s.lastDuty) {
        s.lastDuty = duty;
        ledcWrite(s.pin, duty);
    }
}

bool ensureAttached(ServoState& s) {
    if (s.attached) {
        return true;
    }
    if (!ledcAttach(s.pin, cfg::SERVO_FREQ_HZ, cfg::SERVO_BITS)) {
        Console.printf("ERR: ledcAttach failed on %s pin GPIO%u\r\n", s.name, s.pin);
        return false;
    }
    s.attached     = true;
    s.lastDuty     = 0xFFFFFFFFUL;
    s.lastUpdateMs = millis();
    return true;
}

}  // namespace

void moveTo(Servo srv, float deg, float degPerSec) {
    ServoState& s = stateOf(srv);
    deg = clampDeg(deg);

    if (degPerSec > 0.0f) {
        if (degPerSec < kMinSlewDegPerSec) degPerSec = kMinSlewDegPerSec;
        if (degPerSec > kMaxSlewDegPerSec) degPerSec = kMaxSlewDegPerSec;
        s.activeSlewDegPerSec = degPerSec;
    } else {
        s.activeSlewDegPerSec = s.defaultSlewDegPerSec;
    }

    if (!ensureAttached(s)) {
        return;
    }

    if (!s.knownPos) {
        s.currentDeg   = deg;
        s.targetDeg    = deg;
        s.knownPos     = true;
        s.lastUpdateMs = millis();
        writePwmUsFloat(s, degToUsFloat(deg));
        Console.printf("WARN: %s servo first move jumps to %.1f deg (no slew)\r\n", s.name, deg);
    } else {
        // Reset frame timer if idle so the first 20 ms step starts cleanly without a catch-up jump
        if (fabsf(s.targetDeg - s.currentDeg) <= 0.01f) {
            s.lastUpdateMs = millis();
        }
        s.targetDeg = deg;
    }
}

void writeUs(Servo srv, float us) {
    ServoState& s = stateOf(srv);
    us = clampUs(us);

    if (!ensureAttached(s)) {
        return;
    }

    const float lo = static_cast<float>(cfg::SERVO_MIN_US);
    const float hi = static_cast<float>(cfg::SERVO_MAX_US);
    float deg = 180.0f * (us - lo) / (hi - lo);
    s.currentDeg   = deg;
    s.targetDeg    = deg;
    s.knownPos     = true;
    s.lastUpdateMs = millis();
    writePwmUsFloat(s, us);
}

void update() {
    uint32_t now = millis();
    for (ServoState& s : gServos) {
        if (!s.attached) {
            continue;
        }
        uint32_t dtMs = now - s.lastUpdateMs;
        if (dtMs < cfg::SERVO_UPDATE_MS) {
            continue;  // Sync updates to the 20 ms (50 Hz) servo frame
        }
        s.lastUpdateMs = now;

        float diff = s.targetDeg - s.currentDeg;
        if (fabsf(diff) <= 0.01f) {
            continue;
        }

        // Cap dt at 100 ms so any blocking CLI call never causes a sudden servo jump
        float dtSec = static_cast<float>(dtMs) / 1000.0f;
        if (dtSec > 0.1f) {
            dtSec = 0.1f;
        }

        float maxStep = s.activeSlewDegPerSec * dtSec;
        if (fabsf(diff) <= maxStep) {
            s.currentDeg = s.targetDeg;
        } else {
            s.currentDeg += (diff > 0.0f) ? maxStep : -maxStep;
        }
        writePwmUsFloat(s, degToUsFloat(s.currentDeg));
    }
}

void detach(Servo srv) {
    ServoState& s = stateOf(srv);
    if (s.attached) {
        ledcDetach(s.pin);
    }
    pinMode(s.pin, OUTPUT);
    digitalWrite(s.pin, LOW);
    s.attached = false;
    s.knownPos = false;
    s.lastDuty = 0xFFFFFFFFUL;
}

bool isAttached(Servo srv) {
    return stateOf(srv).attached;
}

bool isMoving(Servo srv) {
    const ServoState& s = stateOf(srv);
    return s.attached && (fabsf(s.targetDeg - s.currentDeg) > 0.05f);
}

float angle(Servo srv) {
    return stateOf(srv).currentDeg;
}

float targetAngle(Servo srv) {
    return stateOf(srv).targetDeg;
}

float slewSpeed(Servo srv) {
    return stateOf(srv).activeSlewDegPerSec;
}

uint8_t pinOf(Servo srv) {
    return stateOf(srv).pin;
}

// TODO(step2+): verified grip with GPA2 limit-switch 1-step retry

}  // namespace hal::gripper
