#pragma once
#include <Arduino.h>

// Low-level motor driver: sets direction + PWM duty for one motor channel.
//
// arduino-esp32 core 3.x replaced the channel-based LEDC API
// (ledcSetup/ledcAttachPin/ledcWrite(channel,...)) with a pin-based one
// (ledcAttach(pin,freq,res)/ledcWrite(pin,duty)). This class supports both
// via a compile-time check so the sketch builds on either core 2.x or 3.x
// without edits. `ledc_channel` is only used on core 2.x; on 3.x the pin
// itself addresses the LEDC peripheral.
class MotorDriver {
public:
    void begin(uint8_t pwm_pin, uint8_t in1_pin, uint8_t in2_pin, uint8_t ledc_channel);
    // effort in [-1.0, 1.0], negative = reverse
    void setEffort(float effort);
    void stop();

private:
    uint8_t in1_ = 0, in2_ = 0;
    uint8_t pwm_pin_ = 0;
#if !(defined(ESP_ARDUINO_VERSION) && ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0))
    uint8_t ledc_channel_ = 0;
#endif
};

// Differential-drive kinematics: convert (linear.x, angular.z) -> per-wheel
// target angular velocity (rad/s), and the inverse for odometry.
struct WheelSetpoints {
    float left_rad_s;
    float right_rad_s;
};

WheelSetpoints computeWheelSetpoints(float linear_x, float angular_z);

// Given measured wheel angular velocities, compute robot-frame (linear_x, angular_z).
void computeBodyVelocity(float left_rad_s, float right_rad_s,
                          float& linear_x, float& angular_z);
