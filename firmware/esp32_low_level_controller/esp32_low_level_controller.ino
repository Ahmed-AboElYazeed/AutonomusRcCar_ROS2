// ============================================================
// Autonomous RC Car - ESP32-S3 low-level controller
// FreeRTOS + micro-ROS (serial transport)
// Arduino IDE sketch — open esp32_low_level_controller.ino, all .h/.cpp
// files in this folder are compiled together automatically.
//
// Responsibilities:
//  - Subscribe to /cmd_vel (geometry_msgs/Twist), run per-wheel PID to hit
//    the requested body velocity, drive motor PWM.
//  - Poll 4 ultrasonic sensors; if an obstacle is closer than the safety
//    threshold on the face matching the current motion direction, override
//    /cmd_vel locally (this is a *safety* function and must not depend on
//    the Pi being alive or the link being up).
//  - Read IMU and publish sensor_msgs/Imu.
//  - Integrate wheel odometry and publish nav_msgs/Odometry.
//
// Task layout (see config.h for rates/pins):
//  - microROSTask     : executor spin + periodic publish of imu/odom
//  - motorControlTask : 100Hz PID + safety-aware cmd_vel application
//  - ultrasonicTask    : 20Hz safety polling
//  - imuTask           : 50Hz IMU sampling
// ============================================================

#include <Arduino.h>
#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

#include <geometry_msgs/msg/twist.h>
#include <sensor_msgs/msg/imu.h>
#include <nav_msgs/msg/odometry.h>
#include <std_msgs/msg/bool.h>

#include "config.h"
#include "pid.h"
#include "encoder.h"
#include "motor_control.h"
#include "ultrasonic.h"
#include "imu.h"

// ---------------------------------------------------------------
// Shared state (protected by FreeRTOS mutexes, written by one task,
// read by others)
// ---------------------------------------------------------------
struct CmdVelState {
    float linear_x = 0.0f;
    float angular_z = 0.0f;
    uint32_t last_rx_ms = 0;
};

struct SafetyState {
    float front_m = -1.0f, rear_m = -1.0f, left_m = -1.0f, right_m = -1.0f;
    bool override_active = false;
};

struct OdomState {
    float x = 0.0f, y = 0.0f, theta = 0.0f;
    float linear_x = 0.0f, angular_z = 0.0f;
};

struct ImuState {
    ImuSample sample{};
    bool valid = false;
};

static CmdVelState g_cmd_vel;
static SafetyState g_safety;
static OdomState g_odom;
static ImuState g_imu;

static SemaphoreHandle_t g_cmd_vel_mutex;
static SemaphoreHandle_t g_safety_mutex;
static SemaphoreHandle_t g_odom_mutex;
static SemaphoreHandle_t g_imu_mutex;

// ---------------------------------------------------------------
// micro-ROS globals
// ---------------------------------------------------------------
static rcl_subscription_t g_cmd_vel_sub;
static geometry_msgs__msg__Twist g_cmd_vel_msg;

static rcl_publisher_t g_imu_pub;
static sensor_msgs__msg__Imu g_imu_msg;

static rcl_publisher_t g_odom_pub;
static nav_msgs__msg__Odometry g_odom_msg;

static rcl_publisher_t g_safety_pub;
static std_msgs__msg__Bool g_safety_msg;

static rclc_support_t g_support;
static rcl_node_t g_node;
static rclc_executor_t g_executor;
static rcl_allocator_t g_allocator;

#define RCCHECK(fn) do { rcl_ret_t rc = (fn); if (rc != RCL_RET_OK) { return false; } } while (0)

// ---------------------------------------------------------------
// cmd_vel subscription callback (runs in micro-ROS executor context)
// ---------------------------------------------------------------
static void cmdVelCallback(const void* msgin) {
    const geometry_msgs__msg__Twist* msg = (const geometry_msgs__msg__Twist*)msgin;
    if (xSemaphoreTake(g_cmd_vel_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        g_cmd_vel.linear_x = (float)msg->linear.x;
        g_cmd_vel.angular_z = (float)msg->angular.z;
        g_cmd_vel.last_rx_ms = millis();
        xSemaphoreGive(g_cmd_vel_mutex);
    }
}

// ---------------------------------------------------------------
// micro-ROS connection state machine (recommended micro-ROS pattern for
// robust (re)connection - see micro-ROS "ping_pong"/reconnection examples).
// A single fire-and-forget rclc_support_init() at boot only works if the
// agent happens to already be listening at that exact moment; this retries
// forever and also recovers if the agent is later restarted/unplugged.
// ---------------------------------------------------------------
enum MicroRosState {
    MICROROS_WAITING_AGENT,
    MICROROS_AGENT_AVAILABLE,
    MICROROS_AGENT_CONNECTED,
    MICROROS_AGENT_DISCONNECTED,
};

static bool createEntities() {
    g_allocator = rcl_get_default_allocator();
    RCCHECK(rclc_support_init(&g_support, 0, NULL, &g_allocator));
    RCCHECK(rclc_node_init_default(&g_node, "rc_car_esp32_node", "", &g_support));

    RCCHECK(rclc_subscription_init_default(
        &g_cmd_vel_sub, &g_node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
        "cmd_vel"));

    RCCHECK(rclc_publisher_init_best_effort(
        &g_imu_pub, &g_node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu),
        "imu/data"));

    RCCHECK(rclc_publisher_init_best_effort(
        &g_odom_pub, &g_node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry),
        "odom"));

    RCCHECK(rclc_publisher_init_best_effort(
        &g_safety_pub, &g_node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool),
        "safety_stop_active"));

    RCCHECK(rclc_executor_init(&g_executor, &g_support.context, 1, &g_allocator));
    RCCHECK(rclc_executor_add_subscription(
        &g_executor, &g_cmd_vel_sub, &g_cmd_vel_msg, &cmdVelCallback, ON_NEW_DATA));

    return true;
}

static void destroyEntities() {
    // Don't block trying to gracefully close a session that may already be gone.
    rmw_context_t* rmw_context = rcl_context_get_rmw_context(&g_support.context);
    (void)rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);

    rcl_publisher_fini(&g_imu_pub, &g_node);
    rcl_publisher_fini(&g_odom_pub, &g_node);
    rcl_publisher_fini(&g_safety_pub, &g_node);
    rcl_subscription_fini(&g_cmd_vel_sub, &g_node);
    rclc_executor_fini(&g_executor);
    rcl_node_fini(&g_node);
    rclc_support_fini(&g_support);
}

// ---------------------------------------------------------------
// Task: micro-ROS connection state machine + executor spin + periodic
// telemetry publish
// ---------------------------------------------------------------
static void microROSTask(void* pvParameters) {
    (void)pvParameters;

    // jazzy micro_ros_arduino uses the generic no-arg transport init; it
    // opens Serial internally at a fixed 115200 baud (src/default_transport.cpp),
    // so there is no Serial.begin() call here and no baud to configure -
    // the micro-ROS agent on the Pi must also use 115200 (see README).
    set_microros_transports();
    delay(2000); // let the agent-side serial port settle

    // frame ids (fixed strings, no per-loop allocation) - set once, these
    // survive across reconnects since the message structs themselves are
    // static globals, only the rcl entities get torn down/rebuilt.
    g_imu_msg.header.frame_id.data = (char*)"imu_link";
    g_imu_msg.header.frame_id.size = strlen("imu_link");
    g_imu_msg.header.frame_id.capacity = g_imu_msg.header.frame_id.size + 1;

    g_odom_msg.header.frame_id.data = (char*)"odom";
    g_odom_msg.header.frame_id.size = strlen("odom");
    g_odom_msg.header.frame_id.capacity = g_odom_msg.header.frame_id.size + 1;
    g_odom_msg.child_frame_id.data = (char*)"base_link";
    g_odom_msg.child_frame_id.size = strlen("base_link");
    g_odom_msg.child_frame_id.capacity = g_odom_msg.child_frame_id.size + 1;

    MicroRosState state = MICROROS_WAITING_AGENT;
    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(1000 / MICROROS_SPIN_RATE_HZ);
    uint32_t last_imu_pub_ms = 0, last_odom_pub_ms = 0, last_ping_ms = 0;

    for (;;) {
        uint32_t now = millis();

        switch (state) {
        case MICROROS_WAITING_AGENT:
            if (now - last_ping_ms > 500) {
                last_ping_ms = now;
                state = (rmw_uros_ping_agent(100, 1) == RMW_RET_OK)
                            ? MICROROS_AGENT_AVAILABLE
                            : MICROROS_WAITING_AGENT;
            }
            break;

        case MICROROS_AGENT_AVAILABLE:
            if (createEntities()) {
                state = MICROROS_AGENT_CONNECTED;
            } else {
                destroyEntities();
                state = MICROROS_WAITING_AGENT;
            }
            break;

        case MICROROS_AGENT_CONNECTED:
            if (now - last_ping_ms > 200) {
                last_ping_ms = now;
                state = (rmw_uros_ping_agent(100, 1) == RMW_RET_OK)
                            ? MICROROS_AGENT_CONNECTED
                            : MICROROS_AGENT_DISCONNECTED;
            }
            if (state == MICROROS_AGENT_CONNECTED) {
                rclc_executor_spin_some(&g_executor, RCL_MS_TO_NS(5));

                // --- publish IMU ---
                if (now - last_imu_pub_ms >= (1000 / IMU_PUBLISH_RATE_HZ)) {
                    last_imu_pub_ms = now;
                    ImuState imu_copy;
                    if (xSemaphoreTake(g_imu_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                        imu_copy = g_imu;
                        xSemaphoreGive(g_imu_mutex);
                    }
                    if (imu_copy.valid) {
                        g_imu_msg.linear_acceleration.x = imu_copy.sample.accel_x;
                        g_imu_msg.linear_acceleration.y = imu_copy.sample.accel_y;
                        g_imu_msg.linear_acceleration.z = imu_copy.sample.accel_z;
                        g_imu_msg.angular_velocity.x = imu_copy.sample.gyro_x;
                        g_imu_msg.angular_velocity.y = imu_copy.sample.gyro_y;
                        g_imu_msg.angular_velocity.z = imu_copy.sample.gyro_z;
                        if (imu_copy.sample.orientation_valid) {
                            g_imu_msg.orientation.w = imu_copy.sample.orientation_w;
                            g_imu_msg.orientation.x = imu_copy.sample.orientation_x;
                            g_imu_msg.orientation.y = imu_copy.sample.orientation_y;
                            g_imu_msg.orientation.z = imu_copy.sample.orientation_z;
                            g_imu_msg.orientation_covariance[0] = 0.01;
                        } else {
                            // no on-chip fusion: mark orientation unknown per REP-145
                            g_imu_msg.orientation_covariance[0] = -1.0;
                        }
                        rcl_publish(&g_imu_pub, &g_imu_msg, NULL);
                    }
                }

                // --- publish odom + safety flag ---
                if (now - last_odom_pub_ms >= (1000 / ODOM_PUBLISH_RATE_HZ)) {
                    last_odom_pub_ms = now;
                    OdomState odom_copy;
                    if (xSemaphoreTake(g_odom_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                        odom_copy = g_odom;
                        xSemaphoreGive(g_odom_mutex);
                    }
                    g_odom_msg.pose.pose.position.x = odom_copy.x;
                    g_odom_msg.pose.pose.position.y = odom_copy.y;
                    float half_theta = odom_copy.theta * 0.5f;
                    g_odom_msg.pose.pose.orientation.w = cosf(half_theta);
                    g_odom_msg.pose.pose.orientation.z = sinf(half_theta);
                    g_odom_msg.twist.twist.linear.x = odom_copy.linear_x;
                    g_odom_msg.twist.twist.angular.z = odom_copy.angular_z;
                    rcl_publish(&g_odom_pub, &g_odom_msg, NULL);

                    SafetyState safety_copy;
                    if (xSemaphoreTake(g_safety_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                        safety_copy = g_safety;
                        xSemaphoreGive(g_safety_mutex);
                    }
                    g_safety_msg.data = safety_copy.override_active;
                    rcl_publish(&g_safety_pub, &g_safety_msg, NULL);
                }
            }
            break;

        case MICROROS_AGENT_DISCONNECTED:
            // cmd_vel watchdog in motorControlTask already stops the robot
            // once /cmd_vel goes stale (CMD_VEL_TIMEOUT_MS), independent of
            // this state machine, so a dropped link fails safe.
            destroyEntities();
            state = MICROROS_WAITING_AGENT;
            break;
        }

        vTaskDelayUntil(&last_wake, period);
    }
}

// ---------------------------------------------------------------
// Task: 100Hz motor PID control loop + safety override + odom integration
// ---------------------------------------------------------------
static void motorControlTask(void* pvParameters) {
    (void)pvParameters;

    MotorDriver motor_left, motor_right;
    motor_left.begin(MOTOR_L_PWM_PIN, MOTOR_L_IN1_PIN, MOTOR_L_IN2_PIN, 0);
    motor_right.begin(MOTOR_R_PWM_PIN, MOTOR_R_IN1_PIN, MOTOR_R_IN2_PIN, 1);

    Encoder encoder_left, encoder_right;
    encoder_left.begin(ENCODER_L_A_PIN, ENCODER_L_B_PIN);
    encoder_right.begin(ENCODER_R_A_PIN, ENCODER_R_B_PIN);

    PID pid_left(PID_KP, PID_KI, PID_KD, PID_OUTPUT_MIN, PID_OUTPUT_MAX);
    PID pid_right(PID_KP, PID_KI, PID_KD, PID_OUTPUT_MIN, PID_OUTPUT_MAX);

    const float dt = 1.0f / MOTOR_CONTROL_RATE_HZ;
    const TickType_t period = pdMS_TO_TICKS(1000 / MOTOR_CONTROL_RATE_HZ);
    TickType_t last_wake = xTaskGetTickCount();

    const float rad_per_count = (2.0f * PI) / ENCODER_COUNTS_PER_REV;

    for (;;) {
        // 1. Get requested velocity
        float req_linear_x = 0.0f, req_angular_z = 0.0f;
        uint32_t last_rx_ms = 0;
        if (xSemaphoreTake(g_cmd_vel_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            req_linear_x = g_cmd_vel.linear_x;
            req_angular_z = g_cmd_vel.angular_z;
            last_rx_ms = g_cmd_vel.last_rx_ms;
            xSemaphoreGive(g_cmd_vel_mutex);
        }

        // 2. cmd_vel watchdog: stop if link is stale
        if (millis() - last_rx_ms > CMD_VEL_TIMEOUT_MS) {
            req_linear_x = 0.0f;
            req_angular_z = 0.0f;
        }

        // 3. Safety override from ultrasonics (highest priority, on-device)
        SafetyState safety_copy;
        if (xSemaphoreTake(g_safety_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            safety_copy = g_safety;
            xSemaphoreGive(g_safety_mutex);
        }
        bool moving_forward = req_linear_x > 0.02f;
        bool moving_backward = req_linear_x < -0.02f;
        bool blocked_front = moving_forward && safety_copy.front_m > 0 && safety_copy.front_m < US_SAFETY_STOP_M;
        bool blocked_rear  = moving_backward && safety_copy.rear_m  > 0 && safety_copy.rear_m  < US_SAFETY_STOP_M;
        // Side sensors mainly protect turning-in-place / lateral drift; treat
        // as a full stop if extremely close regardless of direction.
        bool blocked_side = (safety_copy.left_m  > 0 && safety_copy.left_m  < US_SAFETY_STOP_M) ||
                             (safety_copy.right_m > 0 && safety_copy.right_m < US_SAFETY_STOP_M);

        if (blocked_front || blocked_rear || blocked_side) {
            req_linear_x = 0.0f;
            req_angular_z = 0.0f;
        }

        // 4. Kinematics -> per-wheel target angular velocity
        WheelSetpoints setpoints = computeWheelSetpoints(req_linear_x, req_angular_z);

        // 5. Measure wheel velocity from encoder deltas
        long delta_left = encoder_left.readAndResetDelta();
        long delta_right = encoder_right.readAndResetDelta();
        float measured_left_rad_s  = (delta_left  * rad_per_count) / dt;
        float measured_right_rad_s = (delta_right * rad_per_count) / dt;

        // 6. PID -> motor effort
        float effort_left  = pid_left.update(setpoints.left_rad_s,  measured_left_rad_s,  dt);
        float effort_right = pid_right.update(setpoints.right_rad_s, measured_right_rad_s, dt);

        if (req_linear_x == 0.0f && req_angular_z == 0.0f) {
            // Fully stopped command: cut power instead of fighting PID noise.
            motor_left.stop();
            motor_right.stop();
            pid_left.reset();
            pid_right.reset();
        } else {
            motor_left.setEffort(effort_left);
            motor_right.setEffort(effort_right);
        }

        // 7. Odometry integration (simple Euler; robot_localization on the Pi
        //    fuses this with IMU for the final estimate)
        float body_linear_x, body_angular_z;
        computeBodyVelocity(measured_left_rad_s, measured_right_rad_s, body_linear_x, body_angular_z);

        if (xSemaphoreTake(g_odom_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            g_odom.theta += body_angular_z * dt;
            g_odom.x += body_linear_x * cosf(g_odom.theta) * dt;
            g_odom.y += body_linear_x * sinf(g_odom.theta) * dt;
            g_odom.linear_x = body_linear_x;
            g_odom.angular_z = body_angular_z;
            xSemaphoreGive(g_odom_mutex);
        }

        vTaskDelayUntil(&last_wake, period);
    }
}

// ---------------------------------------------------------------
// Task: 20Hz ultrasonic safety polling
// ---------------------------------------------------------------
static void ultrasonicTask(void* pvParameters) {
    (void)pvParameters;

    UltrasonicSensor us_front, us_rear, us_left, us_right;
    us_front.begin(US_FRONT_TRIG_PIN, US_FRONT_ECHO_PIN);
    us_rear.begin(US_REAR_TRIG_PIN, US_REAR_ECHO_PIN);
    us_left.begin(US_LEFT_TRIG_PIN, US_LEFT_ECHO_PIN);
    us_right.begin(US_RIGHT_TRIG_PIN, US_RIGHT_ECHO_PIN);

    const TickType_t period = pdMS_TO_TICKS(1000 / ULTRASONIC_RATE_HZ);
    TickType_t last_wake = xTaskGetTickCount();

    for (;;) {
        // Sequential reads to avoid cross-talk between sensors firing at once.
        float front = us_front.readDistanceM();
        vTaskDelay(pdMS_TO_TICKS(5));
        float rear = us_rear.readDistanceM();
        vTaskDelay(pdMS_TO_TICKS(5));
        float left = us_left.readDistanceM();
        vTaskDelay(pdMS_TO_TICKS(5));
        float right = us_right.readDistanceM();

        bool override_active =
            (front > 0 && front < US_SAFETY_STOP_M) ||
            (rear  > 0 && rear  < US_SAFETY_STOP_M) ||
            (left  > 0 && left  < US_SAFETY_STOP_M) ||
            (right > 0 && right < US_SAFETY_STOP_M);

        if (xSemaphoreTake(g_safety_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            g_safety.front_m = front;
            g_safety.rear_m = rear;
            g_safety.left_m = left;
            g_safety.right_m = right;
            g_safety.override_active = override_active;
            xSemaphoreGive(g_safety_mutex);
        }

        vTaskDelayUntil(&last_wake, period);
    }
}

// ---------------------------------------------------------------
// Task: 50Hz IMU sampling
// ---------------------------------------------------------------
static void imuTask(void* pvParameters) {
    (void)pvParameters;

    ImuSensor imu;
    bool ok = imu.begin();

    const TickType_t period = pdMS_TO_TICKS(1000 / IMU_PUBLISH_RATE_HZ);
    TickType_t last_wake = xTaskGetTickCount();

    for (;;) {
        if (ok) {
            ImuSample sample;
            if (imu.readSample(sample)) {
                if (xSemaphoreTake(g_imu_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                    g_imu.sample = sample;
                    g_imu.valid = true;
                    xSemaphoreGive(g_imu_mutex);
                }
            }
        }
        vTaskDelayUntil(&last_wake, period);
    }
}

// ---------------------------------------------------------------
void setup() {
    g_cmd_vel_mutex = xSemaphoreCreateMutex();
    g_safety_mutex = xSemaphoreCreateMutex();
    g_odom_mutex = xSemaphoreCreateMutex();
    g_imu_mutex = xSemaphoreCreateMutex();

    // Pin to core 0/1 as desired; ESP32-S3 is dual-core so we spread the
    // real-time control loop and the micro-ROS/comm work across cores.
    xTaskCreatePinnedToCore(motorControlTask, "motor_ctrl", 4096, NULL, 5, NULL, 1);
    xTaskCreatePinnedToCore(ultrasonicTask,   "ultrasonic", 3072, NULL, 3, NULL, 1);
    xTaskCreatePinnedToCore(imuTask,          "imu",        3072, NULL, 3, NULL, 0);
    xTaskCreatePinnedToCore(microROSTask,     "micro_ros",  8192, NULL, 4, NULL, 0);
}

void loop() {
    // All work happens in FreeRTOS tasks.
    vTaskDelay(pdMS_TO_TICKS(1000));
}
