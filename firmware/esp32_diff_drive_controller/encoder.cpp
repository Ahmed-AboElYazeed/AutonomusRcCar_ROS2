#include "encoder.h"
#include "config.h"

// ============================================================
// Encoder counters
// ============================================================

volatile int32_t left_ticks = 0;
volatile int32_t right_ticks = 0;


// ============================================================
// Encoder critical section
// ============================================================

portMUX_TYPE encoder_mux =
    portMUX_INITIALIZER_UNLOCKED;


// ============================================================
// Left encoder ISR
// ============================================================

void IRAM_ATTR leftEncoderISR()
{
    bool channel_a =
        digitalRead(ENC_L_A);


    bool channel_b =
        digitalRead(ENC_L_B);


    portENTER_CRITICAL_ISR(&encoder_mux);


    if (channel_a == channel_b)
    {
        left_ticks++;
    }
    else
    {
        left_ticks--;
    }


    portEXIT_CRITICAL_ISR(&encoder_mux);
}


// ============================================================
// Right encoder ISR
// ============================================================

void IRAM_ATTR rightEncoderISR()
{
    bool channel_a =
        digitalRead(ENC_R_A);


    bool channel_b =
        digitalRead(ENC_R_B);


    portENTER_CRITICAL_ISR(&encoder_mux);


    if (channel_a == channel_b)
    {
        right_ticks++;
    }
    else
    {
        right_ticks--;
    }


    portEXIT_CRITICAL_ISR(&encoder_mux);
}


// ============================================================
// Pin setup + interrupt attach
// ============================================================

void encoderInit()
{
    pinMode(ENC_L_A, INPUT_PULLUP);

    pinMode(ENC_L_B, INPUT_PULLUP);

    pinMode(ENC_R_A, INPUT_PULLUP);

    pinMode(ENC_R_B, INPUT_PULLUP);


    attachInterrupt(
        digitalPinToInterrupt(ENC_L_A),
        leftEncoderISR,
        CHANGE
    );


    attachInterrupt(
        digitalPinToInterrupt(ENC_R_A),
        rightEncoderISR,
        CHANGE
    );
}
