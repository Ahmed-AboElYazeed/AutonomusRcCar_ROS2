// ============================================================
// Test 1: Encoder pulses-per-revolution (PPR/CPR) measurement
//
// Purpose: measure the REAL counts-per-revolution of your JGA25-370 +
// encoder before trusting ENCODER_COUNTS_PER_REV in config.h - gearbox
// ratio and encoder PPR vary by SKU. (Already run once: measured 990
// counts/rev, set in config.h - rerun if you swap encoders/motors.)
//
// No micro-ROS, no motors driven - this only reads encoders, so it's safe
// to run before any of the rest of the system is wired up. Standalone
// sketch: does not depend on any other file in this repo.
//
// How to use:
//   1. Wire ONLY the two encoder channels (A/B) for each wheel you want to
//      test - see pin defines below, edit to match your actual wiring.
//   2. Upload, open Serial Monitor at 115200 baud.
//   3. Send any character (e.g. type "r" and hit Enter) to zero both
//      counters.
//   4. By hand, rotate one wheel EXACTLY N full revolutions (N=10
//      recommended - more revolutions = less error from imprecise hand
//      counting). Watch the live count for the wheel you're turning; ignore
//      the other column.
//   5. Read the printed count once you stop. Real CPR = count / N.
//   6. Back in firmware/esp32_low_level_controller/config.h, set
//      ENCODER_COUNTS_PER_REV to your measured number.
//   7. Repeat for the other wheel - gearboxes can vary slightly between
//      units, worth checking both rather than assuming they match.
// ============================================================

#include <Arduino.h>

// ---- Pin map: edit to match your wiring (defaults match the main
// firmware's config.h left/right encoder pins) ----
#define ENCODER_L_A_PIN  5
#define ENCODER_L_B_PIN  4
#define ENCODER_R_A_PIN  6
#define ENCODER_R_B_PIN  7

#define PRINT_INTERVAL_MS  250

// ---- Minimal quadrature encoder reader (same decode logic as the main
// firmware's Encoder class, inlined here so this sketch has no
// dependencies) ----
class SimpleEncoder {
public:
    void begin(uint8_t pin_a, uint8_t pin_b) {
        pin_a_ = pin_a;
        pin_b_ = pin_b;
        pinMode(pin_a_, INPUT_PULLUP);
        pinMode(pin_b_, INPUT_PULLUP);
        attachInterruptArg(digitalPinToInterrupt(pin_a_), isrHandler, this, CHANGE);
    }

    void reset() {
        noInterrupts();
        count_ = 0;
        interrupts();
    }

    long read() const {
        noInterrupts();
        long c = count_;
        interrupts();
        return c;
    }

private:
    // Declared here, DEFINED OUTSIDE THE CLASS BODY below (not inline in
    // the class). A GCC-xtensa bug mishandles the literal-pool section
    // naming for IRAM_ATTR C++ methods defined inline inside a class body,
    // producing "dangerous relocation: l32r: literal placed after use" at
    // link time even for a single, self-contained ISR. Defining it out of
    // line avoids the bug.
    static void IRAM_ATTR isrHandler(void* arg);

    uint8_t pin_a_ = 0, pin_b_ = 0;
    volatile long count_ = 0;
};

void IRAM_ATTR SimpleEncoder::isrHandler(void* arg) {
    SimpleEncoder* self = static_cast<SimpleEncoder*>(arg);
    bool a = digitalRead(self->pin_a_);
    bool b = digitalRead(self->pin_b_);
    if (a == b) self->count_++;
    else self->count_--;
}

SimpleEncoder g_left_enc;
SimpleEncoder g_right_enc;
uint32_t g_last_print_ms = 0;

void setup() {
    Serial.begin(115200);
    delay(1000);

    g_left_enc.begin(ENCODER_L_A_PIN, ENCODER_L_B_PIN);
    g_right_enc.begin(ENCODER_R_A_PIN, ENCODER_R_B_PIN);

    Serial.println();
    Serial.println("=== Encoder PPR/CPR test ===");
    Serial.println("Send any character to zero both counters.");
    Serial.println("Rotate a wheel by hand exactly N full revolutions, then");
    Serial.println("read the count below and compute CPR = count / N.");
    Serial.println();
}

void loop() {
    if (Serial.available() > 0) {
        while (Serial.available() > 0) Serial.read(); // drain
        g_left_enc.reset();
        g_right_enc.reset();
        Serial.println(">>> counters reset to 0 <<<");
    }

    uint32_t now = millis();
    if (now - g_last_print_ms >= PRINT_INTERVAL_MS) {
        g_last_print_ms = now;
        Serial.print("left_count=");
        Serial.print(g_left_enc.read());
        Serial.print("   right_count=");
        Serial.println(g_right_enc.read());
    }
}
