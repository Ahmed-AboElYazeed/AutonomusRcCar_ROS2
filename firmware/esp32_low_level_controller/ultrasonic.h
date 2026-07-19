#pragma once
#include <Arduino.h>

// Blocking HC-SR04 style trig/echo read with timeout, used sequentially
// (one sensor at a time) from a dedicated FreeRTOS task so it never blocks
// the motor control loop. Returns meters, or -1.0f on timeout/no echo.
class UltrasonicSensor {
public:
    void begin(uint8_t trig_pin, uint8_t echo_pin);
    float readDistanceM();

private:
    uint8_t trig_pin_ = 0, echo_pin_ = 0;
    static constexpr uint32_t kTimeoutUs = 25000; // ~4.3m round trip max
};
