#pragma once

// ============================================================
// Stop both motors (also used for initial pin setup / on error)
// ============================================================

void stopMotors();


// ============================================================
// Set signed PWM command for one motor
//
// positive = forward, negative = reverse
// ============================================================

void setLeftMotorPWM(int pwm_command);
void setRightMotorPWM(int pwm_command);
