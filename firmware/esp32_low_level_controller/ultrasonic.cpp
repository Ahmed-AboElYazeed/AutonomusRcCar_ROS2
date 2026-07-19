#include "ultrasonic.h"
#include "config.h"

void UltrasonicSensor::begin(uint8_t trig_pin, uint8_t echo_pin) {
    trig_pin_ = trig_pin;
    echo_pin_ = echo_pin;
    pinMode(trig_pin_, OUTPUT);
    pinMode(echo_pin_, INPUT);
    digitalWrite(trig_pin_, LOW);
}

float UltrasonicSensor::readDistanceM() {
    digitalWrite(trig_pin_, LOW);
    delayMicroseconds(2);
    digitalWrite(trig_pin_, HIGH);
    delayMicroseconds(10);
    digitalWrite(trig_pin_, LOW);

    unsigned long duration_us = pulseIn(echo_pin_, HIGH, kTimeoutUs);
    if (duration_us == 0) {
        return -1.0f; // timeout / no echo
    }
    float distance_m = (duration_us * 0.000343f) / 2.0f; // speed of sound ~343 m/s
    if (distance_m > US_MAX_RANGE_M) {
        return -1.0f;
    }
    return distance_m;
}
