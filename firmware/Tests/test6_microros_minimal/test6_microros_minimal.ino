// Minimal micro-ROS smoke test: node + 1 publisher only.
// LED on GPIO 2: solid = connected, off = waiting, blink fast = error

#include <Arduino.h>
#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <std_msgs/msg/int32.h>

#define LED_PIN 2
#define RCCHECK(fn) do { rcl_ret_t rc = (fn); if (rc != RCL_RET_OK) { error_loop(); } } while (0)

static rclc_support_t support;
static rcl_node_t node;
static rclc_executor_t executor;
static rcl_allocator_t allocator;
static rcl_publisher_t pub;
static std_msgs__msg__Int32 msg;

static uint32_t ping_ms = 0;
static bool connected = false;

void error_loop() {
    while (1) {
        digitalWrite(LED_PIN, (millis() / 200) & 1);  // fast blink = error
        delay(50);
    }
}

void setup() {
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, LOW);
    set_microros_transports();
    delay(2000);
}

void loop() {
    uint32_t now = millis();

    if (!connected) {
        if (now - ping_ms > 500) {
            ping_ms = now;
            if (rmw_uros_ping_agent(100, 1) == RMW_RET_OK) {
                allocator = rcl_get_default_allocator();
                RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
                RCCHECK(rclc_node_init_default(&node, "minimal_test_node", "", &support));
                RCCHECK(rclc_publisher_init_best_effort(
                    &pub, &node,
                    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32),
                    "minimal_test"));
                RCCHECK(rclc_executor_init(&executor, &support.context, 0, &allocator));
                connected = true;
                digitalWrite(LED_PIN, HIGH);
            }
        }
    } else {
        static uint32_t t = 0;
        if (now - t >= 100) {
            t = now;
            msg.data = (int32_t)(now / 1000);
            rcl_publish(&pub, &msg, NULL);
        }
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(5));
        if (now - ping_ms > 200) {
            ping_ms = now;
            if (rmw_uros_ping_agent(100, 1) != RMW_RET_OK) {
                connected = false;
                digitalWrite(LED_PIN, LOW);
            }
        }
    }
}
