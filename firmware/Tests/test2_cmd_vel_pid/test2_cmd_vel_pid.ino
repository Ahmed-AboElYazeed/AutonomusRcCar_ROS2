// ============================================================
// Test 2: cmd_vel reception + single-wheel PID test
//
// Purpose: verify /cmd_vel is actually reaching the ESP32 over micro-ROS
// and behaving correctly BEFORE trusting the full firmware's PID tuning.
// Drives ONE motor (left, by default) against its real encoder using the
// same PID logic as the main firmware, and continuously prints what it
// received/computed so you can watch the loop work in real time.
//
// Standalone sketch - does not depend on any other file in this repo, so
// it's safe to open on its own in the Arduino IDE.
//
// WHY A SECOND SERIAL PORT FOR DEBUG PRINTS:
// micro-ROS owns Serial (the USB port) for its own binary protocol once
// set_microros_transports() is called - printing plain text on top of that
// would corrupt the XRCE-DDS byte stream the agent is parsing. So debug
// output here goes out Serial1 on the ESP32-S3's hardware UART0 pins
// (43=TX, 44=RX by default) instead. If you don't have a USB-serial adapter
// wired to those pins, the sketch still runs fine - you just won't see the
// prints. (Alternative: view retained state via `ros2 topic echo /cmd_vel`
// on the Pi side instead of wiring a second UART.)
//
// How to use:
//   1. Wire the left motor driver + left encoder (pins below - edit to
//      match your actual wiring; defaults match the main firmware's
//      config.h left-side pins).
//   2. If you haven't already, run test1_encoder_ppr first and update
//      ENCODER_COUNTS_PER_REV below with your measured value.
//   3. Flash this, start the micro-ROS agent on the Pi (same as for the
//      main firmware - see firmware/esp32_low_level_controller/README.md),
//      and optionally wire a USB-serial adapter to UART0 (pins 43/44) to
//      watch the debug prints.
//   4. From the Pi:
//        ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \
//          "{linear: {x: 0.2, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}" -r 10
//      The wheel should turn and track ~0.2 m/s equivalent wheel speed.
//      Stop the publisher (Ctrl+C) and confirm the wheel stops within
//      CMD_VEL_TIMEOUT_MS (watchdog test).
//   5. Tune PID_KP/KI/KD below with the wheel off the ground, watching the
//      setpoint/measured columns in the debug print to judge overshoot and
//      settling time, then copy the tuned values back into the main
//      firmware's config.h.
//
// MONITORING OVER ROS (no second UART needed):
// Besides the Serial1 debug prints, this publishes two topics so you can
// watch/plot the loop from the Pi without any extra wiring:
//   /wheel_speed_mps   (std_msgs/Float32) - measured wheel linear speed, m/s
//   /cmd_vel_error_mps (std_msgs/Float32) - requested linear.x minus measured
//                                            wheel speed, m/s (post-watchdog,
//                                            so it reads 0-target when stale)
//   ros2 topic echo /wheel_speed_mps
//   ros2 topic echo /cmd_vel_error_mps
//   ros2 run rqt_plot rqt_plot /wheel_speed_mps/data /cmd_vel_error_mps/data
// ============================================================

#include <Arduino.h>
#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <geometry_msgs/msg/twist.h>
#include <std_msgs/msg/float32.h>

// ---- Pin map: edit to match your wiring (defaults match the main
// firmware's config.h left motor/encoder pins) ----
#define MOTOR_PWM_PIN     15
#define MOTOR_IN1_PIN     16
#define MOTOR_IN2_PIN     17
#define ENCODER_A_PIN     5
#define ENCODER_B_PIN     4

#define PWM_FREQ_HZ         20000
#define PWM_RESOLUTION_BITS 10
#define PWM_MAX             ((1 << PWM_RESOLUTION_BITS) - 1)

// ---- Debug output UART (separate from the Serial/USB port micro-ROS owns) ----
#define DEBUG_SERIAL       Serial1
#define DEBUG_BAUD         115200
#define DEBUG_RX_PIN       44
#define DEBUG_TX_PIN       43
#define DEBUG_PRINT_MS     250

// ---- Wheel geometry + encoder CPR ----
// Measured via test1_encoder_ppr: 990 counts/rev.
#define WHEEL_RADIUS_M          0.0325f
#define ENCODER_COUNTS_PER_REV  990.0f

#define CONTROL_RATE_HZ      50
#define CMD_VEL_TIMEOUT_MS   500

// ---- PID gains: same starting point as the main firmware, tune here ----
#define PID_KP  46.0f
#define PID_KI  20.0f
#define PID_KD  0.0f
#define PID_OUTPUT_MIN  -1.0f
#define PID_OUTPUT_MAX   1.0f

// ---------------------------------------------------------------
// Minimal PID (same logic as the main firmware's PID class, inlined so
// this sketch has no cross-file dependencies)
// ---------------------------------------------------------------
class PID {
public:
    PID(float kp, float ki, float kd, float out_min, float out_max)
        : kp_(kp), ki_(ki), kd_(kd), out_min_(out_min), out_max_(out_max) {}

    void reset() { integral_ = 0.0f; prev_error_ = 0.0f; first_ = true; }

    float update(float setpoint, float measured, float dt) {
        if (dt <= 0.0f) return 0.0f;
        float error = setpoint - measured;
        float derivative = first_ ? 0.0f : (error - prev_error_) / dt;
        first_ = false;

        float unsat = kp_ * error + ki_ * integral_ + kd_ * derivative;
        bool sat_high = unsat > out_max_;
        bool sat_low = unsat < out_min_;
        if (!((sat_high && error > 0) || (sat_low && error < 0))) {
            integral_ += error * dt;
        }

        float out = kp_ * error + ki_ * integral_ + kd_ * derivative;
        if (out > out_max_) out = out_max_;
        if (out < out_min_) out = out_min_;
        prev_error_ = error;
        return out;
    }

private:
    float kp_, ki_, kd_;
    float out_min_, out_max_;
    float integral_ = 0.0f;
    float prev_error_ = 0.0f;
    bool first_ = true;
};

// ---------------------------------------------------------------
// Minimal quadrature encoder (same decode logic as the main firmware)
// ---------------------------------------------------------------
class SimpleEncoder {
public:
    void begin(uint8_t pin_a, uint8_t pin_b) {
        pin_a_ = pin_a;
        pin_b_ = pin_b;
        pinMode(pin_a_, INPUT_PULLUP);
        pinMode(pin_b_, INPUT_PULLUP);
        attachInterruptArg(digitalPinToInterrupt(pin_a_), isrHandler, this, CHANGE);
    }
    long readAndResetDelta() {
        noInterrupts();
        long c = count_;
        interrupts();
        long delta = c - last_;
        last_ = c;
        return delta;
    }
private:
    // Declared here, DEFINED OUTSIDE THE CLASS BODY below (not inline in
    // the class). A GCC-xtensa bug mishandles the literal-pool section
    // naming for IRAM_ATTR C++ methods defined inline inside a class body,
    // producing "dangerous relocation: l32r: literal placed after use" at
    // link time even for a single, self-contained ISR. Defining it out of
    // line avoids the bug.
    static void IRAM_ATTR isrHandler(void* arg);

    uint8_t pin_a_ = 0, pin_b_ = 0;
    volatile long count_ = 0;
    long last_ = 0;
};

void IRAM_ATTR SimpleEncoder::isrHandler(void* arg) {
    SimpleEncoder* self = static_cast<SimpleEncoder*>(arg);
    bool a = digitalRead(self->pin_a_);
    bool b = digitalRead(self->pin_b_);
    if (a == b) self->count_++; else self->count_--;
}

// ---------------------------------------------------------------
// Minimal motor driver (core 2.x/3.x-portable LEDC, same as the main
// firmware's MotorDriver)
// ---------------------------------------------------------------
class MotorDriver {
public:
    void begin(uint8_t pwm_pin, uint8_t in1_pin, uint8_t in2_pin) {
        in1_ = in1_pin; in2_ = in2_pin; pwm_pin_ = pwm_pin;
        pinMode(in1_, OUTPUT); pinMode(in2_, OUTPUT);
        digitalWrite(in1_, LOW); digitalWrite(in2_, LOW);
#if defined(ESP_ARDUINO_VERSION) && ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
        ledcAttach(pwm_pin_, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
        ledcWrite(pwm_pin_, 0);
#else
        ledcSetup(0, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
        ledcAttachPin(pwm_pin_, 0);
        ledcWrite(0, 0);
#endif
    }
    void setEffort(float effort) {
        if (effort > 1.0f) effort = 1.0f;
        if (effort < -1.0f) effort = -1.0f;
        if (effort >= 0.0f) { digitalWrite(in1_, HIGH); digitalWrite(in2_, LOW); }
        else { digitalWrite(in1_, LOW); digitalWrite(in2_, HIGH); effort = -effort; }
        uint32_t duty = (uint32_t)(effort * PWM_MAX);
#if defined(ESP_ARDUINO_VERSION) && ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
        ledcWrite(pwm_pin_, duty);
#else
        ledcWrite(0, duty);
#endif
    }
    void stop() {
        digitalWrite(in1_, LOW); digitalWrite(in2_, LOW);
#if defined(ESP_ARDUINO_VERSION) && ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
        ledcWrite(pwm_pin_, 0);
#else
        ledcWrite(0, 0);
#endif
    }
private:
    uint8_t in1_ = 0, in2_ = 0, pwm_pin_ = 0;
};

// ---------------------------------------------------------------
// micro-ROS: cmd_vel subscription only, with the same retry/reconnect
// state machine as the main firmware (see esp32_low_level_controller.ino
// for the full explanation of why this matters).
// ---------------------------------------------------------------
static rclc_support_t g_support;
static rcl_node_t g_node;
static rclc_executor_t g_executor;
static rcl_allocator_t g_allocator;
static rcl_subscription_t g_cmd_vel_sub;
static geometry_msgs__msg__Twist g_cmd_vel_msg;

static rcl_publisher_t g_speed_pub;
static std_msgs__msg__Float32 g_speed_msg;
static rcl_publisher_t g_error_pub;
static std_msgs__msg__Float32 g_error_msg;

volatile float g_target_linear_x = 0.0f;
volatile float g_target_angular_z = 0.0f;
volatile uint32_t g_last_cmd_vel_ms = 0;

#define RCCHECK(fn) do { rcl_ret_t rc = (fn); if (rc != RCL_RET_OK) { return false; } } while (0)

static void cmdVelCallback(const void* msgin) {
    const geometry_msgs__msg__Twist* msg = (const geometry_msgs__msg__Twist*)msgin;
    g_target_linear_x = (float)msg->linear.x;
    g_target_angular_z = (float)msg->angular.z;
    g_last_cmd_vel_ms = millis();
}

static bool createEntities() {
    g_allocator = rcl_get_default_allocator();
    RCCHECK(rclc_support_init(&g_support, 0, NULL, &g_allocator));
    RCCHECK(rclc_node_init_default(&g_node, "cmd_vel_pid_test_node", "", &g_support));
    RCCHECK(rclc_subscription_init_default(
        &g_cmd_vel_sub, &g_node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
        "cmd_vel"));
    RCCHECK(rclc_publisher_init_best_effort(
        &g_speed_pub, &g_node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32),
        "wheel_speed_mps"));
    RCCHECK(rclc_publisher_init_best_effort(
        &g_error_pub, &g_node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32),
        "cmd_vel_error_mps"));
    RCCHECK(rclc_executor_init(&g_executor, &g_support.context, 1, &g_allocator));
    RCCHECK(rclc_executor_add_subscription(
        &g_executor, &g_cmd_vel_sub, &g_cmd_vel_msg, &cmdVelCallback, ON_NEW_DATA));
    return true;
}

static void destroyEntities() {
    rmw_context_t* rmw_context = rcl_context_get_rmw_context(&g_support.context);
    (void)rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);
    rcl_subscription_fini(&g_cmd_vel_sub, &g_node);
    rcl_publisher_fini(&g_speed_pub, &g_node);
    rcl_publisher_fini(&g_error_pub, &g_node);
    rclc_executor_fini(&g_executor);
    rcl_node_fini(&g_node);
    rclc_support_fini(&g_support);
}

enum MicroRosState { WAITING_AGENT, AGENT_AVAILABLE, AGENT_CONNECTED, AGENT_DISCONNECTED };
static MicroRosState g_state = WAITING_AGENT;

// ---------------------------------------------------------------
SimpleEncoder g_encoder;
MotorDriver g_motor;
PID g_pid(PID_KP, PID_KI, PID_KD, PID_OUTPUT_MIN, PID_OUTPUT_MAX);

uint32_t g_last_ping_ms = 0;
uint32_t g_last_control_ms = 0;
uint32_t g_last_debug_ms = 0;

void setup() {
    set_microros_transports();
    delay(2000);

    DEBUG_SERIAL.begin(DEBUG_BAUD, SERIAL_8N1, DEBUG_RX_PIN, DEBUG_TX_PIN);
    DEBUG_SERIAL.println();
    DEBUG_SERIAL.println("=== cmd_vel + single-wheel PID test ===");
    DEBUG_SERIAL.println("Waiting for micro-ROS agent...");

    g_encoder.begin(ENCODER_A_PIN, ENCODER_B_PIN);
    g_motor.begin(MOTOR_PWM_PIN, MOTOR_IN1_PIN, MOTOR_IN2_PIN);
}

void loop() {
    uint32_t now = millis();

    // --- micro-ROS connection state machine (see main firmware for details) ---
    switch (g_state) {
    case WAITING_AGENT:
        if (now - g_last_ping_ms > 500) {
            g_last_ping_ms = now;
            if (rmw_uros_ping_agent(100, 1) == RMW_RET_OK) {
                g_state = AGENT_AVAILABLE;
            }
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
            if (rmw_uros_ping_agent(100, 1) != RMW_RET_OK) {
                g_state = AGENT_DISCONNECTED;
            }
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

    // --- PID control loop, fixed rate regardless of micro-ROS state ---
    if (now - g_last_control_ms >= (1000 / CONTROL_RATE_HZ)) {
        float dt = (now - g_last_control_ms) / 1000.0f;
        g_last_control_ms = now;

        float target_linear_x = g_target_linear_x;
        // cmd_vel watchdog: stop if stale, same as the main firmware
        if (now - g_last_cmd_vel_ms > CMD_VEL_TIMEOUT_MS) {
            target_linear_x = 0.0f;
        }

        float target_rad_s = target_linear_x / WHEEL_RADIUS_M;

        long delta = g_encoder.readAndResetDelta();
        float rad_per_count = (2.0f * PI) / ENCODER_COUNTS_PER_REV;
        float measured_rad_s = (delta * rad_per_count) / dt;

        float effort = g_pid.update(target_rad_s, measured_rad_s, dt);

        if (target_linear_x == 0.0f) {
            g_motor.stop();
            g_pid.reset();
            effort = 0.0f;
        } else {
            g_motor.setEffort(effort);
        }

        // --- publish wheel speed + error for monitoring (ros2 topic echo / rqt_plot) ---
        float measured_speed_mps = measured_rad_s * WHEEL_RADIUS_M;
        float error_mps = target_linear_x - measured_speed_mps;
        if (g_state == AGENT_CONNECTED) {
            g_speed_msg.data = measured_speed_mps;
            rcl_publish(&g_speed_pub, &g_speed_msg, NULL);
            g_error_msg.data = error_mps;
            rcl_publish(&g_error_pub, &g_error_msg, NULL);
        }

        // --- debug print, throttled independently of the control rate ---
        if (now - g_last_debug_ms >= DEBUG_PRINT_MS) {
            g_last_debug_ms = now;
            DEBUG_SERIAL.print("cmd_vel: linear_x=");
            DEBUG_SERIAL.print(g_target_linear_x, 3);
            DEBUG_SERIAL.print(" angular_z=");
            DEBUG_SERIAL.print(g_target_angular_z, 3);
            DEBUG_SERIAL.print("  | setpoint_rad_s=");
            DEBUG_SERIAL.print(target_rad_s, 3);
            DEBUG_SERIAL.print(" measured_rad_s=");
            DEBUG_SERIAL.print(measured_rad_s, 3);
            DEBUG_SERIAL.print(" speed_mps=");
            DEBUG_SERIAL.print(measured_speed_mps, 3);
            DEBUG_SERIAL.print(" error_mps=");
            DEBUG_SERIAL.print(error_mps, 3);
            DEBUG_SERIAL.print(" effort=");
            DEBUG_SERIAL.print(effort, 3);
            DEBUG_SERIAL.print("  | agent=");
            DEBUG_SERIAL.print(g_state == AGENT_CONNECTED ? "connected" : "waiting");
            DEBUG_SERIAL.print(" stale=");
            DEBUG_SERIAL.println((now - g_last_cmd_vel_ms > CMD_VEL_TIMEOUT_MS) ? "yes" : "no");
        }
    }
}
