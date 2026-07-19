#pragma once

#include <Arduino.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

// ============================================================
// FreeRTOS: control runs in its own task (controlTask, see the
// .ino), separate from the micro-ROS executor/publish task
// (microROSTask). The variables below are the shared state
// between them - all reads/writes from outside control.cpp MUST
// go through controlGetSnapshot(), which takes control_mux for a
// short critical section. Do not read the raw externs directly
// from another task; they're only exposed for control.cpp's own
// internal use and for cmdVelCallback (which runs on whichever
// task calls rclc_executor_spin_some).
// ============================================================

extern portMUX_TYPE control_mux;

extern float target_left_rad_s;
extern float target_right_rad_s;

extern float raw_left_rad_s;
extern float raw_right_rad_s;

extern float measured_left_rad_s;
extern float measured_right_rad_s;

extern int left_pwm_command;
extern int right_pwm_command;

extern uint32_t last_cmd_ms;


// ============================================================
// Consistent, mutex-protected copy of everything telemetry needs.
// Safe to call from any task.
// ============================================================

struct ControlSnapshot
{
    float target_left_rad_s;
    float target_right_rad_s;
    float measured_left_rad_s;
    float measured_right_rad_s;
    int left_pwm_command;
    int right_pwm_command;
};

ControlSnapshot controlGetSnapshot();


// ============================================================
// Reset PI state (e.g. after an invalid dt)
// ============================================================

void resetLeftPI();
void resetRightPI();


// ============================================================
// Snapshot current encoder ticks as the "previous" baseline.
// Called once from setup(), after encoderInit().
// ============================================================

void controlInitEncoderHistory();


// ============================================================
// Run one control step: read encoders, compute PI, drive motors.
// Does NOT touch micro-ROS/rcl at all (no publishing) - call this
// only from controlTask. Publishing measured state is microROSTask's
// job, via controlGetSnapshot().
// ============================================================

void runControlStep(float dt);


// ============================================================
// cmd_vel subscriber: creates the subscription and registers the
// callback with the given executor. Called once from setup(),
// from whichever task owns the executor (microROSTask).
// ============================================================

void controlInitSubscription(rcl_node_t *node, rclc_executor_t *executor);
