#include "control.h"

#include <math.h>
#include <geometry_msgs/msg/twist.h>

#include "config.h"
#include "encoder.h"
#include "motor.h"
#include "ros_error.h"

// ============================================================
// Shared-state mutex (FreeRTOS: controlTask writes measured
// speed/pwm and reads target/watchdog state; microROSTask's
// cmdVelCallback writes target/watchdog state and reads nothing
// here directly - all cross-task reads go through
// controlGetSnapshot()). Same short-critical-section pattern as
// encoder_mux in encoder.cpp.
// ============================================================

portMUX_TYPE control_mux = portMUX_INITIALIZER_UNLOCKED;


// ============================================================
// Wheel targets
// ============================================================

float target_left_rad_s = 0.0f;
float target_right_rad_s = 0.0f;


// ============================================================
// Raw measured speed
// ============================================================

float raw_left_rad_s = 0.0f;
float raw_right_rad_s = 0.0f;


// ============================================================
// Filtered measured speed
// ============================================================

float measured_left_rad_s = 0.0f;
float measured_right_rad_s = 0.0f;


// ============================================================
// PI integral state
// ============================================================

static float left_integral = 0.0f;
static float right_integral = 0.0f;


// ============================================================
// Previous target direction
// ============================================================

static int previous_left_direction = 0;
static int previous_right_direction = 0;


// ============================================================
// PWM commands
// ============================================================

// Signed values:
//
// positive = forward
// negative = reverse

int left_pwm_command = 0;
int right_pwm_command = 0;


// ============================================================
// Encoder speed calculation state
// ============================================================

static int32_t previous_left_ticks = 0;
static int32_t previous_right_ticks = 0;


// ============================================================
// Command watchdog timing state
// ============================================================

uint32_t last_cmd_ms = 0;


// ============================================================
// cmd_vel subscriber + message
// ============================================================

static rcl_subscription_t cmd_vel_subscriber;
static geometry_msgs__msg__Twist cmd_vel_msg;


// ============================================================
// Limit float value
// ============================================================

static float limitFloat(float value, float minimum, float maximum)
{
    if (value > maximum)
    {
        return maximum;
    }


    if (value < minimum)
    {
        return minimum;
    }


    return value;
}


// ============================================================
// Reset left PI
// ============================================================

void resetLeftPI()
{
    left_integral = 0.0f;

    previous_left_direction = 0;

    left_pwm_command = 0;
}


// ============================================================
// Reset right PI
// ============================================================

void resetRightPI()
{
    right_integral = 0.0f;

    previous_right_direction = 0;

    right_pwm_command = 0;
}


// ============================================================
// Snapshot current encoder ticks as the "previous" baseline
// ============================================================

void controlInitEncoderHistory()
{
    portENTER_CRITICAL(&encoder_mux);


    previous_left_ticks =
        left_ticks;


    previous_right_ticks =
        right_ticks;


    portEXIT_CRITICAL(&encoder_mux);
}


// ============================================================
// cmd_vel callback
// ============================================================

void cmdVelCallback(const void *msg_in)
{
    const geometry_msgs__msg__Twist *msg =
        (const geometry_msgs__msg__Twist *)msg_in;


    // Read robot linear speed.

    float linear_velocity =
        msg->linear.x;


    // Read robot angular speed.

    float angular_velocity =
        msg->angular.z;


    // ========================================================
    // Differential-drive inverse kinematics
    // ========================================================

    float left_velocity =
        linear_velocity -
        (
            angular_velocity *
            WHEEL_SEPARATION /
            2.0f
        );


    float right_velocity =
        linear_velocity +
        (
            angular_velocity *
            WHEEL_SEPARATION /
            2.0f
        );


    // ========================================================
    // Convert m/s to rad/s + limit targets
    // ========================================================

    float new_target_left =
        limitFloat(
            left_velocity / WHEEL_RADIUS,
            -MAX_TARGET_RAD_S,
            MAX_TARGET_RAD_S
        );

    float new_target_right =
        limitFloat(
            right_velocity / WHEEL_RADIUS,
            -MAX_TARGET_RAD_S,
            MAX_TARGET_RAD_S
        );


    // ========================================================
    // Save targets + receive time together under one short
    // critical section - this callback runs on whichever
    // task/core calls rclc_executor_spin_some (microROSTask),
    // while controlTask reads these from a different task.
    // ========================================================

    portENTER_CRITICAL(&control_mux);

    target_left_rad_s = new_target_left;
    target_right_rad_s = new_target_right;
    last_cmd_ms = millis();

    portEXIT_CRITICAL(&control_mux);
}


// ============================================================
// Calculate signed PI motor command
// ============================================================

static int calculatePICommand(
    float target_rad_s,
    float measured_rad_s,
    float dt,
    float kp,
    float ki,
    float *integral,
    int *previous_direction
)
{
    // ========================================================
    // Stop command
    // ========================================================

    if (fabsf(target_rad_s) < 0.05f)
    {
        *integral = 0.0f;

        *previous_direction = 0;

        return 0;
    }


    // ========================================================
    // Find target direction
    // ========================================================

    int target_direction;


    if (target_rad_s > 0.0f)
    {
        target_direction = 1;
    }
    else
    {
        target_direction = -1;
    }


    // ========================================================
    // Reset integral when direction changes
    // ========================================================

    if (target_direction != *previous_direction)
    {
        *integral = 0.0f;

        *previous_direction =
            target_direction;
    }


    // ========================================================
    // Convert target to magnitude
    // ========================================================

    float target_magnitude =
        fabsf(target_rad_s);


    // ========================================================
    // Measured speed in target direction
    // ========================================================

    float measured_along_direction =
        measured_rad_s *
        (float)target_direction;


    // ========================================================
    // Speed error
    // ========================================================

    float error =
        target_magnitude -
        measured_along_direction;


    // ========================================================
    // Feedforward
    // ========================================================

    float feedforward_pwm =
        (
            target_magnitude /
            MOTOR_NOMINAL_RAD_S
        )
        *
        255.0f;


    feedforward_pwm =
        limitFloat(
            feedforward_pwm,
            0.0f,
            255.0f
        );


    // ========================================================
    // Candidate integral
    // ========================================================

    float candidate_integral =
        *integral +
        (error * dt);


    candidate_integral =
        limitFloat(
            candidate_integral,
            INTEGRAL_MIN,
            INTEGRAL_MAX
        );


    // ========================================================
    // Candidate controller output
    // ========================================================

    float candidate_output =
        feedforward_pwm +
        (kp * error) +
        (ki * candidate_integral);


    // ========================================================
    // Anti-windup
    // ========================================================

    bool allow_integral = false;


    // Output not saturated.

    if (
        candidate_output > 0.0f &&
        candidate_output < 255.0f
    )
    {
        allow_integral = true;
    }


    // High saturation and negative error.

    if (
        candidate_output >= 255.0f &&
        error < 0.0f
    )
    {
        allow_integral = true;
    }


    // Low saturation and positive error.

    if (
        candidate_output <= 0.0f &&
        error > 0.0f
    )
    {
        allow_integral = true;
    }


    if (allow_integral)
    {
        *integral =
            candidate_integral;
    }


    // ========================================================
    // Final PWM magnitude
    // ========================================================

    float pwm_magnitude =
        feedforward_pwm +
        (kp * error) +
        (ki * (*integral));


    pwm_magnitude =
        limitFloat(
            pwm_magnitude,
            0.0f,
            255.0f
        );


    // ========================================================
    // Apply target direction
    // ========================================================

    int pwm_command =
        target_direction *
        (int)roundf(pwm_magnitude);


    return pwm_command;
}


// ============================================================
// Run both motor controllers
// ============================================================

void runControlStep(float dt)
{
    // ========================================================
    // Validate dt
    // ========================================================

    if (dt <= 0.0f || dt > 0.2f)
    {
        resetLeftPI();

        resetRightPI();


        setLeftMotorPWM(0);

        setRightMotorPWM(0);


        return;
    }


    // ========================================================
    // Read encoder counters
    // ========================================================

    int32_t current_left_ticks;

    int32_t current_right_ticks;


    portENTER_CRITICAL(&encoder_mux);


    current_left_ticks =
        left_ticks;


    current_right_ticks =
        right_ticks;


    portEXIT_CRITICAL(&encoder_mux);


    // ========================================================
    // Calculate encoder deltas
    // ========================================================

    int32_t delta_left_ticks =
        current_left_ticks -
        previous_left_ticks;


    int32_t delta_right_ticks =
        current_right_ticks -
        previous_right_ticks;


    // Save current positions.

    previous_left_ticks =
        current_left_ticks;


    previous_right_ticks =
        current_right_ticks;


    // ========================================================
    // Calculate raw left wheel speed
    // ========================================================

    raw_left_rad_s =
        LEFT_ENCODER_SIGN *
        (
            ((float)delta_left_ticks * TWO_PI_F) /
            (TICKS_PER_REV_LEFT * dt)
        );


    // ========================================================
    // Calculate raw right wheel speed
    // ========================================================

    raw_right_rad_s =
        RIGHT_ENCODER_SIGN *
        (
            ((float)delta_right_ticks * TWO_PI_F) /
            (TICKS_PER_REV_RIGHT * dt)
        );


    // ========================================================
    // Filter left/right measured speed (single writer - this
    // task - so reading these globals' previous values here
    // needs no lock; only cross-task readers do)
    // ========================================================

    float filtered_left =
        (SPEED_FILTER_ALPHA * raw_left_rad_s) +
        ((1.0f - SPEED_FILTER_ALPHA) * measured_left_rad_s);

    float filtered_right =
        (SPEED_FILTER_ALPHA * raw_right_rad_s) +
        ((1.0f - SPEED_FILTER_ALPHA) * measured_right_rad_s);


    // ========================================================
    // Read target + command watchdog, under lock (target is
    // written by cmdVelCallback, which may run on a different
    // task/core)
    // ========================================================

    float local_target_left;
    float local_target_right;
    uint32_t local_last_cmd_ms;

    portENTER_CRITICAL(&control_mux);
    local_target_left = target_left_rad_s;
    local_target_right = target_right_rad_s;
    local_last_cmd_ms = last_cmd_ms;
    portEXIT_CRITICAL(&control_mux);

    bool command_timeout =
        (millis() - local_last_cmd_ms) >
        CMD_TIMEOUT_MS;

    if (command_timeout)
    {
        local_target_left = 0.0f;
        local_target_right = 0.0f;
    }


    // ========================================================
    // Left PI
    // ========================================================

    int new_left_pwm =
        calculatePICommand(
            local_target_left,
            filtered_left,
            dt,
            KP_LEFT,
            KI_LEFT,
            &left_integral,
            &previous_left_direction
        );


    // ========================================================
    // Right PI
    // ========================================================

    int new_right_pwm =
        calculatePICommand(
            local_target_right,
            filtered_right,
            dt,
            KP_RIGHT,
            KI_RIGHT,
            &right_integral,
            &previous_right_direction
        );


    // ========================================================
    // Publish the watchdog-adjusted target back too, so
    // telemetry (read via controlGetSnapshot() from
    // microROSTask) shows 0 once /cmd_vel goes stale, same as
    // before. Written together with measured/pwm under one
    // critical section - this is the only place these four
    // cross-task-read fields get updated.
    // ========================================================

    portENTER_CRITICAL(&control_mux);
    measured_left_rad_s = filtered_left;
    measured_right_rad_s = filtered_right;
    left_pwm_command = new_left_pwm;
    right_pwm_command = new_right_pwm;
    if (command_timeout)
    {
        target_left_rad_s = 0.0f;
        target_right_rad_s = 0.0f;
    }
    portEXIT_CRITICAL(&control_mux);


    // ========================================================
    // Apply both motor outputs
    // ========================================================

    setLeftMotorPWM(new_left_pwm);
    setRightMotorPWM(new_right_pwm);
}


// ============================================================
// cmd_vel subscriber
// ============================================================

void controlInitSubscription(rcl_node_t *node, rclc_executor_t *executor)
{
    RCCHECK(
        rclc_subscription_init_default(
            &cmd_vel_subscriber,
            node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(
                geometry_msgs,
                msg,
                Twist
            ),
            "/cmd_vel"
        )
    );


    RCCHECK(
        rclc_executor_add_subscription(
            executor,
            &cmd_vel_subscriber,
            &cmd_vel_msg,
            &cmdVelCallback,
            ON_NEW_DATA
        )
    );
}


// ============================================================
// Mutex-protected snapshot for telemetry (called from
// microROSTask, which is a different task/core than
// controlTask)
// ============================================================

ControlSnapshot controlGetSnapshot()
{
    ControlSnapshot snap;

    portENTER_CRITICAL(&control_mux);
    snap.target_left_rad_s = target_left_rad_s;
    snap.target_right_rad_s = target_right_rad_s;
    snap.measured_left_rad_s = measured_left_rad_s;
    snap.measured_right_rad_s = measured_right_rad_s;
    snap.left_pwm_command = left_pwm_command;
    snap.right_pwm_command = right_pwm_command;
    portEXIT_CRITICAL(&control_mux);

    return snap;
}
