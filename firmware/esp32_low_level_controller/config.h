#pragma once
// ============================================================
// Autonomous RC Car - ESP32-S3 low-level controller
// Pin map, physical constants, task timing.
// Adjust pin numbers to match your actual wiring.
// ============================================================
#include <Arduino.h>

// ---------------- Motor driver pins (e.g. TB6612FNG / BTS7960) ----------------
// Left motor
#define MOTOR_L_PWM_PIN     12
#define MOTOR_L_IN1_PIN     13
#define MOTOR_L_IN2_PIN     14
// Right motor
#define MOTOR_R_PWM_PIN     15
#define MOTOR_R_IN1_PIN     16
#define MOTOR_R_IN2_PIN     17

#define PWM_FREQ_HZ         20000
#define PWM_RESOLUTION_BITS 10
#define PWM_MAX             ((1 << PWM_RESOLUTION_BITS) - 1)

// ---------------- JGA25-370 quadrature encoders ----------------
#define ENCODER_L_A_PIN     5
#define ENCODER_L_B_PIN     4

#define ENCODER_R_A_PIN     7
#define ENCODER_R_B_PIN     6

// Measured directly via firmware/Tests/test1_encoder_ppr (hand-spun 1 full
// output-shaft revolution, read the raw count) - 990 counts/rev. Set
// directly rather than as gear_ratio * pulses_per_rev * 4, since the
// measured value is what actually matters and the gearbox/PPR breakdown
// isn't known for this unit.
#define ENCODER_COUNTS_PER_REV  990.0f

// ---------------- Robot / wheel geometry (must match rc_car_description URDF) --
#define WHEEL_RADIUS_M       0.0325f
#define WHEEL_SEPARATION_M   0.182f

// ---------------- Ultrasonic sensors (HC-SR04 style, trig/echo) ----------------
// NOTE: moved off GPIO17 (was colliding with MOTOR_L_IN1_PIN=17 above - same
// pin driven as both a motor direction line and an ultrasonic trigger) and
// off GPIO35/36/37 (reserved for octal PSRAM data lines on many ESP32-S3
// modules, e.g. N16R8 - using them as GPIO can cause boot crashes/resets on
// those boards). Verify these against your actual board's pinout before
// wiring; any free GPIO works, these are just clear of the known gotchas.
#define US_FRONT_TRIG_PIN   8
#define US_FRONT_ECHO_PIN   18
#define US_REAR_TRIG_PIN    9
#define US_REAR_ECHO_PIN    10
#define US_LEFT_TRIG_PIN    11
#define US_LEFT_ECHO_PIN    38
#define US_RIGHT_TRIG_PIN   21
#define US_RIGHT_ECHO_PIN   47

#define US_MAX_RANGE_M       4.0f
#define US_SAFETY_STOP_M     0.15f   // hard stop distance
#define US_SAFETY_SLOW_M     0.35f   // start slowing down distance

// ---------------- IMU: MPU6050 (I2C, Adafruit_MPU6050 library) ----------------
#define IMU_I2C_SDA_PIN      1
#define IMU_I2C_SCL_PIN      2
#define IMU_I2C_FREQ_HZ      400000
#define IMU_MPU6050_ADDR     0x68   // AD0 pin low (default); 0x69 if AD0 tied high

// ---------------- Task rates ----------------
#define MOTOR_CONTROL_RATE_HZ   100   // PID loop
#define ULTRASONIC_RATE_HZ      20    // safety polling
#define IMU_PUBLISH_RATE_HZ     50
#define ODOM_PUBLISH_RATE_HZ    30
#define MICROROS_SPIN_RATE_HZ   100
#define CMD_VEL_TIMEOUT_MS       500  // stop motors if no cmd_vel received in time

// ---------------- PID gains (starting point, tune on hardware) ----------------
#define PID_KP  2.0f
#define PID_KI  3.0f
#define PID_KD  0.0f
#define PID_OUTPUT_MIN  -1.0f   // normalized motor effort
#define PID_OUTPUT_MAX   1.0f
