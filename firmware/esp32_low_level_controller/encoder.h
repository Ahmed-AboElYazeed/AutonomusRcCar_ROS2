#pragma once
#include <Arduino.h>

// Quadrature encoder reader for JGA25-370 motors, driven by GPIO interrupts
// on the A channel with B channel read for direction. Counts are signed
// (positive = forward). Thread-safe read via atomic-ish snapshot (volatile
// + noInterrupts/interrupts around the 32-bit read, which is fine on ESP32).
class Encoder {
public:
    void begin(uint8_t pin_a, uint8_t pin_b);
    long readAndResetDelta();   // returns count delta since last call, resets accumulator
    long readTotal() const { return count_; }

private:
    // Single IRAM_ATTR ISR with no internal call to another IRAM function -
    // splitting this into a trampoline that calls a separate IRAM member
    // function can trigger a Xtensa linker error ("dangerous relocation:
    // l32r: literal placed after use") for small functions, because the
    // literal pool for the cross-function call can end up placed after the
    // l32r that references it. Keeping it all in one function avoids that.
    static void IRAM_ATTR isrHandler(void* arg);

    uint8_t pin_a_ = 0, pin_b_ = 0;
    volatile long count_ = 0;
    long last_read_count_ = 0;
};
