#include "encoder.h"

// ESP32 supports per-pin ISRs with lambda-free C trampolines when using
// attachInterruptArg. We keep a tiny static table since we only have 2 encoders.
namespace {
Encoder* g_instances[2] = {nullptr, nullptr};
}

void Encoder::begin(uint8_t pin_a, uint8_t pin_b) {
    pin_a_ = pin_a;
    pin_b_ = pin_b;
    pinMode(pin_a_, INPUT_PULLUP);
    pinMode(pin_b_, INPUT_PULLUP);

    if (g_instances[0] == nullptr) {
        g_instances[0] = this;
    } else {
        g_instances[1] = this;
    }
    attachInterruptArg(digitalPinToInterrupt(pin_a_), isrHandler, this, CHANGE);
}

void IRAM_ATTR Encoder::isrHandler(void* arg) {
    Encoder* self = static_cast<Encoder*>(arg);
    bool a = digitalRead(self->pin_a_);
    bool b = digitalRead(self->pin_b_);
    // Standard quadrature decode: direction determined by relative phase of A/B.
    if (a == b) {
        self->count_++;
    } else {
        self->count_--;
    }
}

long Encoder::readAndResetDelta() {
    noInterrupts();
    long current = count_;
    interrupts();
    long delta = current - last_read_count_;
    last_read_count_ = current;
    return delta;
}
