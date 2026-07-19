// ============================================================
// Test 4: RIGHT motor PI tuning
//
// Purpose: tune KP_RIGHT/KI_RIGHT (and, if needed,
// TICKS_PER_REV_RIGHT) against the RIGHT wheel only, in isolation
// from the left side. This is the exact PI + feedforward +
// anti-windup algorithm from
// firmware/esp32_diff_drive_controller/control.cpp
// (calculatePICommand), copied verbatim and applied to one motor -
// not a simplified stand-in.
//
// Standalone sketch - does not depend on any other file in this
// repo, so it's safe to open on its own in the Arduino IDE.
//
// cmd_vel handling: uses the SAME differential-drive inverse
// kinematics as the full controller (right = linear.x + angular.z *
// WHEEL_SEPARATION/2), so a turning command affects this wheel's
// target exactly like it would in the full two-wheel controller -
// tune with realistic inputs, not just straight-line commands.
//
// WHY A SECOND SERIAL PORT FOR DEBUG PRINTS:
// micro-ROS owns Serial (the USB port) for its own binary protocol
// once set_microros_transports() is called. Debug output goes out
// Serial1 on the ESP32-S3's hardware UART0 pins (43=TX, 44=RX)
// instead. No adapter wired there? The sketch still runs fine, you
// just won't see the prints - use the ROS topics below instead.
//
// How to use:
//   1. Wire the right motor driver + right encoder (pins below
//      match firmware/esp32_diff_drive_controller/config.h).
//   2. If you haven't measured it, run test1_encoder_ppr and update
//      TICKS_PER_REV_RIGHT below (the "ppr parameter").
//   3. Flash, start the micro-ROS agent on the Pi:
//        ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyACM0 -b 115200
//   4. Publish a straight-line command (angular.z=0 isolates this
//      wheel from turning-induced target changes):
//        ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \
//          "{linear: {x: 0.2, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}" -r 10
//   5. Watch /tune/right_target_rad_s, /tune/right_measured_rad_s,
//      /tune/right_error_rad_s, /tune/right_pwm - e.g.:
//        ros2 run rqt_plot rqt_plot /tune/right_target_rad_s/data /tune/right_measured_rad_s/data
//   6. Adjust KP_RIGHT/KI_RIGHT below, reflash, repeat. Once happy,
//      copy the values into firmware/esp32_diff_drive_controller/config.cpp.
//   7. Ctrl+C the publisher and confirm the wheel stops within
//      CMD_TIMEOUT_MS (watchdog test).
// ============================================================

#include <Arduino.h>
#include <math.h>

#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <geometry_msgs/msg/twist.h>
#include <std_msgs/msg/float32.h>
#include <std_msgs/msg/int32.h>

// ---- Pin map: matches esp32_diff_drive_controller/config.h right side ----
#define ENC_R_A      7
#define ENC_R_B      6
#define MOTOR_R_ENA  15
#define MOTOR_R_IN1  16
#define MOTOR_R_IN2  17

// ---- Encoder PPR (the "ppr parameter") ----
// Measure via firmware/Tests/test1_encoder_ppr if you haven't already.
// Left and right encoders can differ slightly between units - this is
// the RIGHT side's value specifically, kept independent of the left
// test's copy so you can tune/verify each side on its own.
#define TICKS_PER_REV_RIGHT  970.0f

#define TWO_PI_F 6.28318530718f

// ---- Robot geometry (only needed to convert /cmd_vel into this wheel's
// target rad/s using the real diff-drive kinematics) ----
const float WHEEL_SEPARATION = 0.195f;
const float WHEEL_RADIUS     = 0.0325f;

// ---- Motor nominal speed (feedforward reference) ----
// GA25-370: 200 RPM ~= 20.94 rad/s
const float MOTOR_NOMINAL_RAD_S = 20.943951f;

// ---- Timing ----
#define CONTROL_PERIOD_US  20000UL   // 50 Hz
#define CMD_TIMEOUT_MS     500UL
#define DEBUG_PRINT_MS     250UL

#define MAX_TARGET_RAD_S   18.0f

// ---- PI gains: tune these ----
float KP_RIGHT = 6.0f;
float KI_RIGHT = 0.8f;

const float INTEGRAL_MIN = -100.0f;
const float INTEGRAL_MAX = 100.0f;

const float SPEED_FILTER_ALPHA = 0.25f;

// Forward physical wheel movement must produce positive measured rad/s -
// change to -1.0 if it doesn't.
const float RIGHT_ENCODER_SIGN = 1.0f;

// Positive target must move the wheel forward - change to -1 if mirrored.
const int RIGHT_MOTOR_SIGN = 1;

// ---- Debug output UART (separate from the Serial/USB port micro-ROS owns) ----
#define DEBUG_SERIAL   Serial1
#define DEBUG_BAUD     115200
#define DEBUG_RX_PIN   44
#define DEBUG_TX_PIN   43

// ============================================================
// Encoder ISR + state (plain free function, matching the working
// reference firmware's pattern exactly - not a class)
// ============================================================

volatile int32_t right_ticks = 0;
portMUX_TYPE encoder_mux = portMUX_INITIALIZER_UNLOCKED;

void IRAM_ATTR rightEncoderISR()
{
    bool channel_a = digitalRead(ENC_R_A);
    bool channel_b = digitalRead(ENC_R_B);

    portENTER_CRITICAL_ISR(&encoder_mux);
    if (channel_a == channel_b) right_ticks++;
    else right_ticks--;
    portEXIT_CRITICAL_ISR(&encoder_mux);
}

// ============================================================
// Motor output
// ============================================================

void stopMotor()
{
    pinMode(MOTOR_R_ENA, OUTPUT);
    pinMode(MOTOR_R_IN1, OUTPUT);
    pinMode(MOTOR_R_IN2, OUTPUT);

    analogWrite(MOTOR_R_ENA, 0);
    digitalWrite(MOTOR_R_IN1, LOW);
    digitalWrite(MOTOR_R_IN2, LOW);
}

void setMotorPWM(int pwm_command)
{
    int corrected_pwm = pwm_command * RIGHT_MOTOR_SIGN;
    corrected_pwm = constrain(corrected_pwm, -255, 255);

    if (corrected_pwm == 0) {
        analogWrite(MOTOR_R_ENA, 0);
        digitalWrite(MOTOR_R_IN1, LOW);
        digitalWrite(MOTOR_R_IN2, LOW);
        return;
    }

    if (corrected_pwm > 0) {
        digitalWrite(MOTOR_R_IN1, HIGH);
        digitalWrite(MOTOR_R_IN2, LOW);
        analogWrite(MOTOR_R_ENA, corrected_pwm);
        return;
    }

    digitalWrite(MOTOR_R_IN1, LOW);
    digitalWrite(MOTOR_R_IN2, HIGH);
    analogWrite(MOTOR_R_ENA, -corrected_pwm);
}

// ============================================================
// Helpers
// ============================================================

float limitFloat(float value, float minimum, float maximum)
{
    if (value > maximum) return maximum;
    if (value < minimum) return minimum;
    return value;
}

// ============================================================
// PI + feedforward + anti-windup, copied verbatim from
// esp32_diff_drive_controller/control.cpp's calculatePICommand,
// applied to a single motor.
// ============================================================

float integral_state = 0.0f;
int previous_direction = 0;

int calculatePICommand(
    float target_rad_s,
    float measured_rad_s,
    float dt,
    float kp,
    float ki,
    float *integral,
    int *previous_dir
)
{
    if (fabsf(target_rad_s) < 0.05f) {
        *integral = 0.0f;
        *previous_dir = 0;
        return 0;
    }

    int target_direction = (target_rad_s > 0.0f) ? 1 : -1;

    if (target_direction != *previous_dir) {
        *integral = 0.0f;
        *previous_dir = target_direction;
    }

    float target_magnitude = fabsf(target_rad_s);
    float measured_along_direction = measured_rad_s * (float)target_direction;
    float error = target_magnitude - measured_along_direction;

    float feedforward_pwm = (target_magnitude / MOTOR_NOMINAL_RAD_S) * 255.0f;
    feedforward_pwm = limitFloat(feedforward_pwm, 0.0f, 255.0f);

    float candidate_integral = *integral + (error * dt);
    candidate_integral = limitFloat(candidate_integral, INTEGRAL_MIN, INTEGRAL_MAX);

    float candidate_output = feedforward_pwm + (kp * error) + (ki * candidate_integral);

    bool allow_integral = false;
    if (candidate_output > 0.0f && candidate_output < 255.0f) allow_integral = true;
    if (candidate_output >= 255.0f && error < 0.0f) allow_integral = true;
    if (candidate_output <= 0.0f && error > 0.0f) allow_integral = true;

    if (allow_integral) *integral = candidate_integral;

    float pwm_magnitude = feedforward_pwm + (kp * error) + (ki * (*integral));
    pwm_magnitude = limitFloat(pwm_magnitude, 0.0f, 255.0f);

    return target_direction * (int)roundf(pwm_magnitude);
}

// ============================================================
// micro-ROS: cmd_vel subscription, telemetry publishers, with
// the same retry/reconnect state machine used across this repo's
// firmware (see esp32_low_level_controller.ino for why it matters).
// ============================================================

static rclc_support_t g_support;
static rcl_node_t g_node;
static rclc_executor_t g_executor;
static rcl_allocator_t g_allocator;
static rcl_subscription_t g_cmd_vel_sub;
static geometry_msgs__msg__Twist g_cmd_vel_msg;

static rcl_publisher_t g_target_pub;
static std_msgs__msg__Float32 g_target_msg;
static rcl_publisher_t g_measured_pub;
static std_msgs__msg__Float32 g_measured_msg;
static rcl_publisher_t g_error_pub;
static std_msgs__msg__Float32 g_error_msg;
static rcl_publisher_t g_pwm_pub;
static std_msgs__msg__Int32 g_pwm_msg;

volatile float g_target_right_rad_s = 0.0f;
volatile uint32_t g_last_cmd_vel_ms = 0;

#define RCCHECK(fn) do { rcl_ret_t rc = (fn); if (rc != RCL_RET_OK) { return false; } } while (0)

void cmdVelCallback(const void* msgin)
{
    const geometry_msgs__msg__Twist* msg = (const geometry_msgs__msg__Twist*)msgin;

    float linear_velocity = (float)msg->linear.x;
    float angular_velocity = (float)msg->angular.z;

    // Same differential-drive inverse kinematics as the full controller.
    float right_velocity = linear_velocity + (angular_velocity * WHEEL_SEPARATION / 2.0f);

    float target = right_velocity / WHEEL_RADIUS;
    target = limitFloat(target, -MAX_TARGET_RAD_S, MAX_TARGET_RAD_S);

    g_target_right_rad_s = target;
    g_last_cmd_vel_ms = millis();
}

static bool createEntities()
{
    g_allocator = rcl_get_default_allocator();
    RCCHECK(rclc_support_init(&g_support, 0, NULL, &g_allocator));
    RCCHECK(rclc_node_init_default(&g_node, "right_pid_tune_node", "", &g_support));

    RCCHECK(rclc_subscription_init_default(
        &g_cmd_vel_sub, &g_node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
        "cmd_vel"));

    RCCHECK(rclc_publisher_init_best_effort(
        &g_target_pub, &g_node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32),
        "tune/right_target_rad_s"));
    RCCHECK(rclc_publisher_init_best_effort(
        &g_measured_pub, &g_node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32),
        "tune/right_measured_rad_s"));
    RCCHECK(rclc_publisher_init_best_effort(
        &g_error_pub, &g_node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32),
        "tune/right_error_rad_s"));
    RCCHECK(rclc_publisher_init_best_effort(
        &g_pwm_pub, &g_node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32),
        "tune/right_pwm"));

    RCCHECK(rclc_executor_init(&g_executor, &g_support.context, 1, &g_allocator));
    RCCHECK(rclc_executor_add_subscription(
        &g_executor, &g_cmd_vel_sub, &g_cmd_vel_msg, &cmdVelCallback, ON_NEW_DATA));

    return true;
}

static void destroyEntities()
{
    rmw_context_t* rmw_context = rcl_context_get_rmw_context(&g_support.context);
    (void)rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);

    rcl_subscription_fini(&g_cmd_vel_sub, &g_node);
    rcl_publisher_fini(&g_target_pub, &g_node);
    rcl_publisher_fini(&g_measured_pub, &g_node);
    rcl_publisher_fini(&g_error_pub, &g_node);
    rcl_publisher_fini(&g_pwm_pub, &g_node);
    rclc_executor_fini(&g_executor);
    rcl_node_fini(&g_node);
    rclc_support_fini(&g_support);
}

enum MicroRosState { WAITING_AGENT, AGENT_AVAILABLE, AGENT_CONNECTED, AGENT_DISCONNECTED };
static MicroRosState g_state = WAITING_AGENT;

// ============================================================
int32_t previous_right_ticks = 0;
float measured_right_rad_s = 0.0f;
int right_pwm_command = 0;

uint32_t g_last_ping_ms = 0;
uint32_t g_last_control_us = 0;
uint32_t g_last_debug_ms = 0;

void setup()
{
    stopMotor();

    set_microros_transports();
    delay(2000);

    DEBUG_SERIAL.begin(DEBUG_BAUD, SERIAL_8N1, DEBUG_RX_PIN, DEBUG_TX_PIN);
    DEBUG_SERIAL.println();
    DEBUG_SERIAL.println("=== RIGHT motor PI tuning ===");
    DEBUG_SERIAL.println("Waiting for micro-ROS agent...");

    pinMode(ENC_R_A, INPUT_PULLUP);
    pinMode(ENC_R_B, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(ENC_R_A), rightEncoderISR, CHANGE);

    portENTER_CRITICAL(&encoder_mux);
    previous_right_ticks = right_ticks;
    portEXIT_CRITICAL(&encoder_mux);

    g_last_control_us = micros();
    g_last_cmd_vel_ms = millis();
}

void loop()
{
    uint32_t now = millis();

    switch (g_state) {
    case WAITING_AGENT:
        if (now - g_last_ping_ms > 500) {
            g_last_ping_ms = now;
            if (rmw_uros_ping_agent(100, 1) == RMW_RET_OK) g_state = AGENT_AVAILABLE;
        }
        break;
    case AGENT_AVAILABLE:
        if (createEntities()) {
            g_state = AGENT_CONNECTED;
            DEBUG_SERIAL.println(">>> agent connected <<<");
        } else {
            destroyEntities();
            g_state = WAITING_AGENT;
        }
        break;
    case AGENT_CONNECTED:
        if (now - g_last_ping_ms > 200) {
            g_last_ping_ms = now;
            if (rmw_uros_ping_agent(100, 1) != RMW_RET_OK) g_state = AGENT_DISCONNECTED;
        }
        if (g_state == AGENT_CONNECTED) {
            rclc_executor_spin_some(&g_executor, RCL_MS_TO_NS(5));
        }
        break;
    case AGENT_DISCONNECTED:
        DEBUG_SERIAL.println(">>> agent disconnected, retrying <<<");
        destroyEntities();
        g_state = WAITING_AGENT;
        break;
    }

    uint32_t now_us = micros();
    uint32_t control_elapsed_us = now_us - g_last_control_us;

    if (control_elapsed_us >= CONTROL_PERIOD_US) {
        float dt = (float)control_elapsed_us / 1000000.0f;
        g_last_control_us = now_us;

        float target = g_target_right_rad_s;
        if (millis() - g_last_cmd_vel_ms > CMD_TIMEOUT_MS) {
            target = 0.0f;
        }

        int32_t current_ticks;
        portENTER_CRITICAL(&encoder_mux);
        current_ticks = right_ticks;
        portEXIT_CRITICAL(&encoder_mux);

        int32_t delta_ticks = current_ticks - previous_right_ticks;
        previous_right_ticks = current_ticks;

        float raw_rad_s = RIGHT_ENCODER_SIGN *
            (((float)delta_ticks * TWO_PI_F) / (TICKS_PER_REV_RIGHT * dt));

        measured_right_rad_s = (SPEED_FILTER_ALPHA * raw_rad_s) +
            ((1.0f - SPEED_FILTER_ALPHA) * measured_right_rad_s);

        right_pwm_command = calculatePICommand(
            target, measured_right_rad_s, dt,
            KP_RIGHT, KI_RIGHT,
            &integral_state, &previous_direction);

        setMotorPWM(right_pwm_command);

        float error = target - measured_right_rad_s;

        if (g_state == AGENT_CONNECTED) {
            g_target_msg.data = target;
            rcl_publish(&g_target_pub, &g_target_msg, NULL);
            g_measured_msg.data = measured_right_rad_s;
            rcl_publish(&g_measured_pub, &g_measured_msg, NULL);
            g_error_msg.data = error;
            rcl_publish(&g_error_pub, &g_error_msg, NULL);
            g_pwm_msg.data = right_pwm_command;
            rcl_publish(&g_pwm_pub, &g_pwm_msg, NULL);
        }

        if (now - g_last_debug_ms >= DEBUG_PRINT_MS) {
            g_last_debug_ms = now;
            DEBUG_SERIAL.print("target=");
            DEBUG_SERIAL.print(target, 3);
            DEBUG_SERIAL.print(" measured=");
            DEBUG_SERIAL.print(measured_right_rad_s, 3);
            DEBUG_SERIAL.print(" error=");
            DEBUG_SERIAL.print(error, 3);
            DEBUG_SERIAL.print(" pwm=");
            DEBUG_SERIAL.print(right_pwm_command);
            DEBUG_SERIAL.print("  | agent=");
            DEBUG_SERIAL.println(g_state == AGENT_CONNECTED ? "connected" : "waiting");
        }
    }

    delay(1);
}
