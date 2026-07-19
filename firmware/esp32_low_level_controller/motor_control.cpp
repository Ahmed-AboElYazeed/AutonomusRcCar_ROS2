#include "motor_control.h"
#include "config.h"

void MotorDriver::begin(uint8_t pwm_pin, uint8_t in1_pin, uint8_t in2_pin, uint8_t ledc_channel) {
    in1_ = in1_pin;
    in2_ = in2_pin;
    pwm_pin_ = pwm_pin;

    pinMode(in1_, OUTPUT);
    pinMode(in2_, OUTPUT);
    digitalWrite(in1_, LOW);
    digitalWrite(in2_, LOW);

#if defined(ESP_ARDUINO_VERSION) && ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
    (void)ledc_channel; // unused on core 3.x: pin itself addresses the LEDC peripheral
    ledcAttach(pwm_pin_, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
    ledcWrite(pwm_pin_, 0);
#else
    ledc_channel_ = ledc_channel;
    ledcSetup(ledc_channel_, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
    ledcAttachPin(pwm_pin_, ledc_channel_);
    ledcWrite(ledc_channel_, 0);
#endif
}

void MotorDriver::setEffort(float effort) {
    if (effort > 1.0f) effort = 1.0f;
    if (effort < -1.0f) effort = -1.0f;

    if (effort >= 0.0f) {
        digitalWrite(in1_, HIGH);
        digitalWrite(in2_, LOW);
    } else {
        digitalWrite(in1_, LOW);
        digitalWrite(in2_, HIGH);
        effort = -effort;
    }
    uint32_t duty = (uint32_t)(effort * PWM_MAX);
#if defined(ESP_ARDUINO_VERSION) && ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
    ledcWrite(pwm_pin_, duty);
#else
    ledcWrite(ledc_channel_, duty);
#endif
}

void MotorDriver::stop() {
    digitalWrite(in1_, LOW);
    digitalWrite(in2_, LOW);
#if defined(ESP_ARDUINO_VERSION) && ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
    ledcWrite(pwm_pin_, 0);
#else
    ledcWrite(ledc_channel_, 0);
#endif
}

WheelSetpoints computeWheelSetpoints(float linear_x, float angular_z) {
    WheelSetpoints ws;
    float v_left  = linear_x - (angular_z * WHEEL_SEPARATION_M / 2.0f);
    float v_right = linear_x + (angular_z * WHEEL_SEPARATION_M / 2.0f);
    ws.left_rad_s  = v_left  / WHEEL_RADIUS_M;
    ws.right_rad_s = v_right / WHEEL_RADIUS_M;
    return ws;
}

void computeBodyVelocity(float left_rad_s, float right_rad_s,
                          float& linear_x, float& angular_z) {
    float v_left  = left_rad_s  * WHEEL_RADIUS_M;
    float v_right = right_rad_s * WHEEL_RADIUS_M;
    linear_x  = (v_left + v_right) / 2.0f;
    angular_z = (v_right - v_left) / WHEEL_SEPARATION_M;
}
