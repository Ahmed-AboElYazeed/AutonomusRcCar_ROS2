// ============================================================
// Test 5: micro-ROS communication + open-loop motor drive
//
// Purpose: isolate micro-ROS from PI control to verify the
// transport (Serial/USB), session establishment, subscription
// (/cmd_vel), and publisher (debug topics) all work on THIS
// ESP32-S3 with THIS library version.
//
// What it does:
//   1. Connects to the micro-ROS agent (Serial/USB CDC)
//   2. Creates a node, subscribes to /cmd_vel, publishes
//      /comm_test/left_pwm (the feedforward PWM it computes)
//   3. Blinks the built-in LED SOLID when AGENT_CONNECTED
//   4. On receiving cmd_vel with linear.x != 0, drives the
//      motor open-loop (feedforward only, no encoder feedback)
//   5. If cmd_vel stops for 500ms, stops the motor and dims LED
//
// Pin assignments match test3_pid_tune_left so you can drop
// this in without rewiring.
//
// Built-in LED: ESP32-S3 DevKitC-1 uses GPIO 2.
// ============================================================

#include <Arduino.h>
#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <geometry_msgs/msg/twist.h>
#include <std_msgs/msg/int32.h>

// ---- Pin map (matches test3_pid_tune_left / config.h left side) ----
#define MOTOR_L_ENA  12
#define MOTOR_L_IN1  13
#define MOTOR_L_IN2  14
#define LED_PIN       2

// ---- Robot geometry (only used for feedforward calculation) ----
const float WHEEL_RADIUS       = 0.0325f;
const float MOTOR_NOMINAL_RAD_S = 20.943951f;
const float MAX_TARGET_RAD_S   = 18.0f;

// ---- Timing ----
#define CMD_TIMEOUT_MS    500UL
#define CONTROL_PERIOD_MS 20UL   // 50 Hz

// ---- Motor direction ----
const int LEFT_MOTOR_SIGN = 1;

// ============================================================
// Motor driver
// ============================================================

void stopMotor()
{
    pinMode(MOTOR_L_ENA, OUTPUT);
    pinMode(MOTOR_L_IN1, OUTPUT);
    pinMode(MOTOR_L_IN2, OUTPUT);
    analogWrite(MOTOR_L_ENA, 0);
    digitalWrite(MOTOR_L_IN1, LOW);
    digitalWrite(MOTOR_L_IN2, LOW);
}

void setMotorPWM(int pwm_command)
{
    int pwm = pwm_command * LEFT_MOTOR_SIGN;
    pwm = constrain(pwm, -255, 255);

    if (pwm == 0) {
        analogWrite(MOTOR_L_ENA, 0);
        digitalWrite(MOTOR_L_IN1, LOW);
        digitalWrite(MOTOR_L_IN2, LOW);
        return;
    }

    if (pwm > 0) {
        digitalWrite(MOTOR_L_IN1, HIGH);
        digitalWrite(MOTOR_L_IN2, LOW);
        analogWrite(MOTOR_L_ENA, pwm);
    } else {
        digitalWrite(MOTOR_L_IN1, LOW);
        digitalWrite(MOTOR_L_IN2, HIGH);
        analogWrite(MOTOR_L_ENA, -pwm);
    }
}

// ============================================================
// micro-ROS
// ============================================================

static rclc_support_t g_support;
static rcl_node_t g_node;
static rclc_executor_t g_executor;
static rcl_allocator_t g_allocator;
static rcl_subscription_t g_cmd_vel_sub;
static geometry_msgs__msg__Twist g_cmd_vel_msg;
static rcl_publisher_t g_pwm_pub;
static std_msgs__msg__Int32 g_pwm_msg;

volatile float g_target_rad_s = 0.0f;
volatile uint32_t g_last_cmd_ms = 0;

#define RCCHECK(fn) do { rcl_ret_t rc = (fn); if (rc != RCL_RET_OK) { return false; } } while (0)

void cmdVelCallback(const void* msgin)
{
    const geometry_msgs__msg__Twist* msg = (const geometry_msgs__msg__Twist*)msgin;
    float linear = msg->linear.x;
    float angular = msg->angular.z;
    // Left wheel from differential drive kinematics
    float left_mps = linear - (angular * 0.182f / 2.0f);
    g_target_rad_s = constrain(left_mps / WHEEL_RADIUS, -MAX_TARGET_RAD_S, MAX_TARGET_RAD_S);
    g_last_cmd_ms = millis();
}

static bool createEntities()
{
    g_allocator = rcl_get_default_allocator();
    RCCHECK(rclc_support_init(&g_support, 0, NULL, &g_allocator));
    RCCHECK(rclc_node_init_default(&g_node, "microros_comm_test", "", &g_support));
    RCCHECK(rclc_subscription_init_default(
        &g_cmd_vel_sub, &g_node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
        "cmd_vel"));
    RCCHECK(rclc_publisher_init_best_effort(
        &g_pwm_pub, &g_node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32),
        "comm_test/left_pwm"));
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
    rcl_publisher_fini(&g_pwm_pub, &g_node);
    rclc_executor_fini(&g_executor);
    rcl_node_fini(&g_node);
    rclc_support_fini(&g_support);
}

enum MicroRosState { WAITING_AGENT, AGENT_AVAILABLE, AGENT_CONNECTED, AGENT_DISCONNECTED };
static MicroRosState g_state = WAITING_AGENT;

// ============================================================

uint32_t g_last_ping_ms = 0;
uint32_t g_last_control_ms = 0;

void setup()
{
    stopMotor();
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, LOW);

    set_microros_transports();
    delay(2000);
}

void loop()
{
    uint32_t now = millis();

    // ---- micro-ROS state machine ----
    switch (g_state) {
    case WAITING_AGENT:
        if (now - g_last_ping_ms > 500) {
            g_last_ping_ms = now;
            if (rmw_uros_ping_agent(100, 1) == RMW_RET_OK) {
                g_state = AGENT_AVAILABLE;
            }
        }
        // Blink slowly while waiting
        digitalWrite(LED_PIN, (now / 500) & 1);
        break;

    case AGENT_AVAILABLE:
        if (createEntities()) {
            g_state = AGENT_CONNECTED;
            digitalWrite(LED_PIN, HIGH);  // solid on = connected
        } else {
            destroyEntities();
            g_state = WAITING_AGENT;
        }
        break;

    case AGENT_CONNECTED:
        if (now - g_last_ping_ms > 200) {
            g_last_ping_ms = now;
            if (rmw_uros_ping_agent(100, 1) != RMW_RET_OK) {
                g_state = AGENT_DISCONNECTED;
                digitalWrite(LED_PIN, LOW);
            }
        }
        if (g_state == AGENT_CONNECTED) {
            rclc_executor_spin_some(&g_executor, RCL_MS_TO_NS(5));
        }
        break;

    case AGENT_DISCONNECTED:
        destroyEntities();
        g_state = WAITING_AGENT;
        break;
    }

    // ---- 50 Hz open-loop motor drive ----
    if (now - g_last_control_ms >= CONTROL_PERIOD_MS) {
        g_last_control_ms = now;

        float target = g_target_rad_s;
        if (now - g_last_cmd_ms > CMD_TIMEOUT_MS) {
            target = 0.0f;
        }

        int pwm = 0;
        if (fabsf(target) >= 0.05f) {
            float magnitude = fabsf(target);
            float ff_pwm = (magnitude / MOTOR_NOMINAL_RAD_S) * 255.0f;
            ff_pwm = constrain(ff_pwm, 0.0f, 255.0f);
            int direction = (target > 0.0f) ? 1 : -1;
            pwm = direction * (int)roundf(ff_pwm);
        }

        setMotorPWM(pwm);

        if (g_state == AGENT_CONNECTED) {
            g_pwm_msg.data = pwm;
            rcl_publish(&g_pwm_pub, &g_pwm_msg, NULL);
        }
    }
}
