#include <Arduino.h>
#include "motor.h"
#include "config.h"
#include "ros_error.h"

// ============================================================
// Stop all motors
// ============================================================

void stopMotors()
{
    // Configure left motor pins.

    pinMode(MOTOR_L_ENA, OUTPUT);

    pinMode(MOTOR_L_IN1, OUTPUT);

    pinMode(MOTOR_L_IN2, OUTPUT);


    // Configure right motor pins.

    pinMode(MOTOR_R_ENA, OUTPUT);

    pinMode(MOTOR_R_IN1, OUTPUT);

    pinMode(MOTOR_R_IN2, OUTPUT);


    // Stop left motor.

    analogWrite(MOTOR_L_ENA, 0);

    digitalWrite(MOTOR_L_IN1, LOW);

    digitalWrite(MOTOR_L_IN2, LOW);


    // Stop right motor.

    analogWrite(MOTOR_R_ENA, 0);

    digitalWrite(MOTOR_R_IN1, LOW);

    digitalWrite(MOTOR_R_IN2, LOW);
}


// ============================================================
// Error loop
// ============================================================

void errorLoop()
{
    stopMotors();


    while (1)
    {
        delay(100);
    }
}


// ============================================================
// Set left motor PWM
// ============================================================

void setLeftMotorPWM(int pwm_command)
{
    int corrected_pwm =
        pwm_command *
        LEFT_MOTOR_SIGN;


    corrected_pwm =
        constrain(
            corrected_pwm,
            -255,
            255
        );


    // ========================================================
    // Stop
    // ========================================================

    if (corrected_pwm == 0)
    {
        analogWrite(MOTOR_L_ENA, 0);

        digitalWrite(MOTOR_L_IN1, LOW);

        digitalWrite(MOTOR_L_IN2, LOW);

        return;
    }


    // ========================================================
    // Forward
    // ========================================================

    if (corrected_pwm > 0)
    {
        digitalWrite(MOTOR_L_IN1, HIGH);

        digitalWrite(MOTOR_L_IN2, LOW);


        analogWrite(
            MOTOR_L_ENA,
            corrected_pwm
        );


        return;
    }


    // ========================================================
    // Reverse
    // ========================================================

    digitalWrite(MOTOR_L_IN1, LOW);

    digitalWrite(MOTOR_L_IN2, HIGH);


    analogWrite(
        MOTOR_L_ENA,
        -corrected_pwm
    );
}


// ============================================================
// Set right motor PWM
// ============================================================

void setRightMotorPWM(int pwm_command)
{
    int corrected_pwm =
        pwm_command *
        RIGHT_MOTOR_SIGN;


    corrected_pwm =
        constrain(
            corrected_pwm,
            -255,
            255
        );


    // ========================================================
    // Stop
    // ========================================================

    if (corrected_pwm == 0)
    {
        analogWrite(MOTOR_R_ENA, 0);

        digitalWrite(MOTOR_R_IN1, LOW);

        digitalWrite(MOTOR_R_IN2, LOW);

        return;
    }


    // ========================================================
    // Forward
    // ========================================================

    if (corrected_pwm > 0)
    {
        digitalWrite(MOTOR_R_IN1, HIGH);

        digitalWrite(MOTOR_R_IN2, LOW);


        analogWrite(
            MOTOR_R_ENA,
            corrected_pwm
        );


        return;
    }


    // ========================================================
    // Reverse
    // ========================================================

    digitalWrite(MOTOR_R_IN1, LOW);

    digitalWrite(MOTOR_R_IN2, HIGH);


    analogWrite(
        MOTOR_R_ENA,
        -corrected_pwm
    );
}
