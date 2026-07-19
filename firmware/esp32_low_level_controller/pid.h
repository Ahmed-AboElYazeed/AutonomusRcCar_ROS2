#pragma once
// Simple discrete PID controller with anti-windup (clamped integral) and
// output saturation. Used per-wheel to track target angular velocity (rad/s).
class PID {
public:
    PID(float kp, float ki, float kd, float out_min, float out_max)
        : kp_(kp), ki_(ki), kd_(kd), out_min_(out_min), out_max_(out_max),
          integral_(0.0f), prev_error_(0.0f), first_update_(true) {}

    void reset() {
        integral_ = 0.0f;
        prev_error_ = 0.0f;
        first_update_ = true;
    }

    void setGains(float kp, float ki, float kd) { kp_ = kp; ki_ = ki; kd_ = kd; }

    // dt in seconds
    float update(float setpoint, float measured, float dt) {
        if (dt <= 0.0f) return 0.0f;
        float error = setpoint - measured;

        float derivative = 0.0f;
        if (!first_update_) {
            derivative = (error - prev_error_) / dt;
        }
        first_update_ = false;

        float output_unsat = kp_ * error + ki_ * integral_ + kd_ * derivative;

        // Anti-windup: only integrate if not already saturated in the
        // direction that would worsen saturation.
        bool saturated_high = output_unsat > out_max_;
        bool saturated_low  = output_unsat < out_min_;
        if (!((saturated_high && error > 0) || (saturated_low && error < 0))) {
            integral_ += error * dt;
        }

        float output = kp_ * error + ki_ * integral_ + kd_ * derivative;
        if (output > out_max_) output = out_max_;
        if (output < out_min_) output = out_min_;

        prev_error_ = error;
        return output;
    }

private:
    float kp_, ki_, kd_;
    float out_min_, out_max_;
    float integral_;
    float prev_error_;
    bool first_update_;
};
