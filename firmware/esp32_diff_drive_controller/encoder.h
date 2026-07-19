#pragma once

#include <Arduino.h>

// ============================================================
// Encoder counters (shared with control.cpp, telemetry.cpp)
// ============================================================

extern volatile int32_t left_ticks;
extern volatile int32_t right_ticks;


// ============================================================
// Encoder critical section
// ============================================================

extern portMUX_TYPE encoder_mux;


// ============================================================
// Pin setup + interrupt attach
// ============================================================

void encoderInit();
