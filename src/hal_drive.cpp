#include "hal_drive.h"

#include <Arduino.h>
#include <driver/gpio.h>

#include "pins.h"
#include "robot_settings.h"

namespace hal::drive {

namespace {

struct Enc {
    uint8_t          a;
    uint8_t          b;
    volatile int32_t count;
    volatile uint8_t prev;
};

DRAM_ATTR const int8_t kQuad[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};

portMUX_TYPE gEncMux = portMUX_INITIALIZER_UNLOCKED;

Enc gEncL = {PIN_ENC_L_A, PIN_ENC_L_B, 0, 0};
Enc gEncR = {PIN_ENC_R_A, PIN_ENC_R_B, 0, 0};

bool     gMotorsActive    = false;
uint32_t gMotorDeadlineMs = 0;

void IRAM_ATTR encIsr(void* arg) {
    auto* e = static_cast<Enc*>(arg);
    uint8_t a = static_cast<uint8_t>(gpio_get_level(static_cast<gpio_num_t>(e->a)));
    uint8_t b = static_cast<uint8_t>(gpio_get_level(static_cast<gpio_num_t>(e->b)));
    uint8_t s = static_cast<uint8_t>((a << 1) | b);

    portENTER_CRITICAL_ISR(&gEncMux);
    int8_t d = kQuad[(e->prev << 2) | s];
    e->count = e->count + d;
    e->prev = s;
    portEXIT_CRITICAL_ISR(&gEncMux);
}

int16_t clampPwm(int16_t v) {
    if (v > cfg::MOTOR_PWM_MAX) {
        return cfg::MOTOR_PWM_MAX;
    }
    if (v < -cfg::MOTOR_PWM_MAX) {
        return -cfg::MOTOR_PWM_MAX;
    }
    return v;
}

void driveSide(uint8_t in1, uint8_t in2, uint8_t pwmPin, int16_t cmd) {
    if (cmd > 0) {
        digitalWrite(in1, HIGH);
        digitalWrite(in2, LOW);
        ledcWrite(pwmPin, static_cast<uint32_t>(cmd));
    } else if (cmd < 0) {
        digitalWrite(in1, LOW);
        digitalWrite(in2, HIGH);
        ledcWrite(pwmPin, static_cast<uint32_t>(-cmd));
    } else {
        // Short brake
        digitalWrite(in1, HIGH);
        digitalWrite(in2, HIGH);
        ledcWrite(pwmPin, 0);
    }
}

void initEncoder(Enc& enc) {
    pinMode(enc.a, INPUT_PULLUP);
    pinMode(enc.b, INPUT_PULLUP);
    uint8_t a = static_cast<uint8_t>(gpio_get_level(static_cast<gpio_num_t>(enc.a)));
    uint8_t b = static_cast<uint8_t>(gpio_get_level(static_cast<gpio_num_t>(enc.b)));
    enc.prev = static_cast<uint8_t>((a << 1) | b);
    enc.count = 0;

    attachInterruptArg(digitalPinToInterrupt(enc.a), encIsr, &enc, CHANGE);
    attachInterruptArg(digitalPinToInterrupt(enc.b), encIsr, &enc, CHANGE);
}

}  // namespace

void safeBootPins() {
    constexpr uint8_t kPins[] = {
        PIN_STBY, PIN_AIN1, PIN_AIN2, PIN_BIN1, PIN_BIN2, PIN_PWMA, PIN_PWMB
    };
    for (uint8_t p : kPins) {
        pinMode(p, OUTPUT);
        digitalWrite(p, LOW);
    }
}

bool begin() {
    safeBootPins();

    bool okA = ledcAttach(PIN_PWMA, cfg::MOTOR_PWM_FREQ_HZ, cfg::MOTOR_PWM_BITS);
    bool okB = ledcAttach(PIN_PWMB, cfg::MOTOR_PWM_FREQ_HZ, cfg::MOTOR_PWM_BITS);
    if (okA) {
        ledcWrite(PIN_PWMA, 0);
    }
    if (okB) {
        ledcWrite(PIN_PWMB, 0);
    }

    initEncoder(gEncL);
    initEncoder(gEncR);
    gMotorsActive = false;
    return okA && okB;
}

void setMotors(int16_t left, int16_t right, uint32_t timeoutMs) {
    int16_t l = clampPwm(left);
    int16_t r = clampPwm(right);

    if (cfg::INVERT_LEFT_MOTOR) {
        l = static_cast<int16_t>(-l);
    }
    if (cfg::INVERT_RIGHT_MOTOR) {
        r = static_cast<int16_t>(-r);
    }

    if (l == 0 && r == 0) {
        stop();
        return;
    }

    driveSide(PIN_AIN1, PIN_AIN2, PIN_PWMA, l);
    driveSide(PIN_BIN1, PIN_BIN2, PIN_PWMB, r);
    digitalWrite(PIN_STBY, HIGH);

    gMotorsActive = true;
    gMotorDeadlineMs = millis() + timeoutMs;
}

void stop() {
    driveSide(PIN_AIN1, PIN_AIN2, PIN_PWMA, 0);
    driveSide(PIN_BIN1, PIN_BIN2, PIN_PWMB, 0);
    digitalWrite(PIN_STBY, LOW);
    gMotorsActive = false;
}

void update() {
    if (gMotorsActive && static_cast<int32_t>(millis() - gMotorDeadlineMs) >= 0) {
        stop();
    }
}

bool isActive() {
    return gMotorsActive;
}

int32_t encLeft() {
    int32_t c = gEncL.count;
    return cfg::INVERT_LEFT_ENC ? -c : c;
}

int32_t encRight() {
    int32_t c = gEncR.count;
    return cfg::INVERT_RIGHT_ENC ? -c : c;
}

void encReset() {
    portENTER_CRITICAL(&gEncMux);
    gEncL.count = 0;
    gEncR.count = 0;
    portEXIT_CRITICAL(&gEncMux);
}

// TODO(step2+): trapezoid speed ramping and straight/turn closed-loop primitives

}  // namespace hal::drive
