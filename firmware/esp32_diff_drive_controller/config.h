#pragma once

// ============================================================
// Autonomous RC Car - differential drive controller
// Configuration: pins, geometry, gains, timing.
//
// Split out of a single-file working sketch, values unchanged.
// ============================================================

#include <Arduino.h>


// ============================================================
// Encoder pins
// ============================================================

#define ENC_L_A 5
#define ENC_L_B 4

#define ENC_R_A 7
#define ENC_R_B 6


// ============================================================
// Motor pins
// ============================================================

#define MOTOR_L_ENA 12
#define MOTOR_L_IN1 13
#define MOTOR_L_IN2 14

#define MOTOR_R_ENA 15
#define MOTOR_R_IN1 16
#define MOTOR_R_IN2 17


// ============================================================
// Robot geometry
// ============================================================

// Wheel separation:
//
// 182.5 mm = 0.1825 m

const float WHEEL_SEPARATION = 0.1825f;


// Wheel diameter:
//
// 65 mm = 0.065 m
//
// Radius:
//
// 0.065 / 2 = 0.0325 m

const float WHEEL_RADIUS = 0.0325f;


// ============================================================
// Encoder configuration
// ============================================================

// Current measured encoder resolution.
//
// Verify separately for each motor if the encoders differ.

#define TICKS_PER_REV_LEFT  970.0f
#define TICKS_PER_REV_RIGHT 970.0f


#define TWO_PI_F 6.28318530718f


// ============================================================
// IMU: MPU6050 (I2C, Adafruit_MPU6050 library)
// ============================================================

// Default ESP32-S3 I2C pins - free in this sketch (not used by any
// encoder/motor pin above).

#define IMU_SDA_PIN      8
#define IMU_SCL_PIN      9
#define IMU_I2C_FREQ_HZ  400000
#define IMU_MPU6050_ADDR 0x68   // AD0 pin low (default); 0x69 if AD0 tied high


// ============================================================
// Motor nominal speed
// ============================================================

// GA25-370:
//
// 200 RPM ~= 20.94 rad/s

const float MOTOR_NOMINAL_RAD_S = 20.943951f;


// ============================================================
// Control timing
// ============================================================

// 20 ms:
//
// 50 Hz control loop

#define CONTROL_PERIOD_US 20000UL


// ============================================================
// Telemetry timing
// ============================================================

// One telemetry message every 20 ms.
//
// Eight topics are published in rotation.
//
// Each topic rate:
//
// 50 / 8 = 6.25 Hz

#define TELEMETRY_SLOT_MS 20UL


// ============================================================
// Command watchdog
// ============================================================

// Stop both motors if cmd_vel disappears
// for more than 500 ms.

#define CMD_TIMEOUT_MS 500UL


// ============================================================
// Maximum wheel speed target
// ============================================================

// Keep some margin below 200 RPM nominal speed.

#define MAX_TARGET_RAD_S 18.0f


// ============================================================
// Left/right PI gains
// ============================================================

// Mutable (not const): kept as plain globals in case a future
// tuning topic/serial command wants to adjust these at runtime.
// Declared here, defined once in config.cpp to avoid multiple-
// definition link errors from this header being included in
// several translation units.

extern float KP_LEFT;
extern float KI_LEFT;

extern float KP_RIGHT;
extern float KI_RIGHT;


// ============================================================
// Integral limits
// ============================================================

const float INTEGRAL_MIN = -100.0f;
const float INTEGRAL_MAX = 100.0f;


// ============================================================
// Speed filter
// ============================================================

// 0.25 gives moderate smoothing.
//
// Higher: faster response but more noise.
// Lower: smoother response but more delay.

const float SPEED_FILTER_ALPHA = 0.25f;


// ============================================================
// Encoder sign correction
// ============================================================

// Forward physical wheel movement must produce
// positive measured rad/s.
//
// Change one sign to -1.0 if needed.

const float LEFT_ENCODER_SIGN = 1.0f;
const float RIGHT_ENCODER_SIGN = 1.0f;


// ============================================================
// Motor direction correction
// ============================================================

// Positive target must move the robot wheel forward.
//
// Because motors are physically mirrored,
// one side may need -1.

const int LEFT_MOTOR_SIGN = 1;
const int RIGHT_MOTOR_SIGN = 1;
