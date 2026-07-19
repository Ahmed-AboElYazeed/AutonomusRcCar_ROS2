#pragma once

// ============================================================
// Error macros
// ============================================================

// errorLoop() is defined in motor.cpp (stops both motors, then
// spins forever) - declared here so RCCHECK can call it from any
// file that includes this header.

void errorLoop();

#define RCCHECK(fn) \
{ \
    rcl_ret_t rc = fn; \
    if (rc != RCL_RET_OK) \
    { \
        errorLoop(); \
    } \
}


#define RCSOFTCHECK(fn) \
{ \
    rcl_ret_t rc = fn; \
    (void)rc; \
}
