// ============================================================
// Autonomous RC Car - differential drive controller
//
// Split into modules from a single-file working sketch (values
// and control algorithm unchanged); additions are publishing the
// measured vehicle velocity on /vehicle_velocity, IMU data
// (MPU6050) on /imu/data, and running on FreeRTOS tasks instead
// of a single bare loop().
//
// WHY FREERTOS: the original bare loop() called
// rclc_executor_spin_some() and then, sequentially, the control
// step + IMU read + telemetry publish, all in one thread. When
// no /cmd_vel is flowing, spin_some() has nothing to receive and
// its underlying serial-transport read can take meaningfully
// longer per call before giving up - and because everything ran
// after it in the same loop iteration, that latency directly
// throttled the control loop and every publish rate along with
// it. Splitting into two tasks removes that coupling:
//   - controlTask   : fixed 50 Hz cadence (vTaskDelayUntil), never
//                      touches rcl/rclc directly - just computes
//                      control.cpp's mutex-protected shared state.
//   - microROSTask  : owns the executor/spin and all rcl_publish()
//                      calls, reads that shared state via
//                      controlGetSnapshot() (control.h) and
//                      imuGetLatestSample() (imu.h) - both take a
//                      short critical section, safe to call from
//                      here even though controlTask writes them
//                      from a different core.
// Only microROSTask ever calls into rcl/rclc - the client library
// isn't meant to be driven from multiple tasks concurrently.
//
// File layout:
//   esp32_diff_drive_controller.ino - setup(), FreeRTOS tasks,
//                                      micro-ROS entity wiring
//   config.h / config.cpp - pins, geometry, gains, timing
//   ros_error.h            - RCCHECK/RCSOFTCHECK, errorLoop()
//   encoder.h / encoder.cpp - quadrature ISRs, tick counters
//   motor.h / motor.cpp     - PWM output, stop, error stop
//   control.h / control.cpp - cmd_vel callback, PI control loop,
//                             controlGetSnapshot() (mutex)
//   imu.h / imu.cpp         - MPU6050 read (I2C), mutex-protected
//   telemetry.h / telemetry.cpp - all publishers, round-robin
//                                  telemetry, vehicle velocity, imu
//
// MPU6050 requires the Adafruit_MPU6050 library (Library Manager:
// "Adafruit MPU6050", plus its "Adafruit Unified Sensor" and
// "Adafruit BusIO" dependencies).
// ============================================================

#include <micro_ros_arduino.h>

#include <rcl/rcl.h>
#include <rcl/error_handling.h>

#include <rclc/rclc.h>
#include <rclc/executor.h>

#include "config.h"
#include "ros_error.h"
#include "encoder.h"
#include "motor.h"
#include "control.h"
#include "imu.h"
#include "telemetry.h"


// ============================================================
// micro-ROS objects (only touched from microROSTask)
// ============================================================

rclc_executor_t executor;

rclc_support_t support;

rcl_allocator_t allocator;

rcl_node_t node;


// ============================================================
// Task: 50 Hz control loop (encoders -> PI -> motors) + IMU read.
// Fixed cadence via vTaskDelayUntil, independent of micro-ROS.
// ============================================================

void controlTask(void *pvParameters)
{
    (void)pvParameters;

    const TickType_t period =
        pdMS_TO_TICKS(CONTROL_PERIOD_US / 1000UL);

    TickType_t last_wake =
        xTaskGetTickCount();

    uint32_t previous_control_us =
        micros();

    for (;;)
    {
        uint32_t now_us =
            micros();

        uint32_t elapsed_us =
            now_us -
            previous_control_us;

        previous_control_us =
            now_us;

        float dt =
            (float)elapsed_us /
            1000000.0f;

        runControlStep(dt);

        imuUpdate();

        vTaskDelayUntil(&last_wake, period);
    }
}


// ============================================================
// Task: micro-ROS executor spin + all telemetry publishing.
// Publishing is throttled to TELEMETRY_SLOT_MS internally, but
// spin_some() itself is called every iteration so incoming
// /cmd_vel is still picked up promptly.
// ============================================================

void microROSTask(void *pvParameters)
{
    (void)pvParameters;

    uint32_t previous_telemetry_ms =
        millis();

    uint32_t previous_ping_ms =
        millis();

    for (;;)
    {
        RCSOFTCHECK(
            rclc_executor_spin_some(
                &executor,
                RCL_MS_TO_NS(5)
            )
        );


        // ====================================================
        // Periodic ping - keeps the client/agent session synced
        // with genuine two-way traffic even when /cmd_vel isn't
        // flowing. Experiment: publish rate was observed to only
        // behave correctly while /cmd_vel was actively arriving;
        // this is the one thing missing here that the other
        // sketches in this repo (which don't show the same
        // symptom) already do periodically. rmw_uros_ping_agent()
        // return value intentionally ignored - this is a keepalive,
        // not a connection gate, so a failed ping shouldn't stop
        // telemetry publishing below.
        // ====================================================

        uint32_t now_ping_ms =
            millis();

        if (
            (now_ping_ms - previous_ping_ms) >=
            200
        )
        {
            previous_ping_ms =
                now_ping_ms;

            rmw_uros_ping_agent(50, 1);
        }


        uint32_t now_ms =
            millis();


        if (
            (now_ms - previous_telemetry_ms) >=
            TELEMETRY_SLOT_MS
        )
        {
            previous_telemetry_ms =
                now_ms;


            telemetryPublishStep();

            telemetryPublishVehicleVelocity();

            telemetryPublishImu();
        }


        vTaskDelay(pdMS_TO_TICKS(5));
    }
}


// ============================================================
// setup()
// ============================================================

void setup()
{
    // ========================================================
    // Stop both motors immediately
    // ========================================================

    stopMotors();


    // ========================================================
    // Start serial micro-ROS transport
    // ========================================================

    set_microros_transports();


    delay(2000);


    // ========================================================
    // Configure encoder pins + attach interrupts
    // ========================================================

    encoderInit();


    // ========================================================
    // Initialize IMU (MPU6050 over I2C)
    // ========================================================

    imuInit();


    // ========================================================
    // Initialize micro-ROS
    // ========================================================

    allocator =
        rcl_get_default_allocator();


    RCCHECK(
        rclc_support_init(
            &support,
            0,
            NULL,
            &allocator
        )
    );


    // ========================================================
    // Create node
    // ========================================================

    RCCHECK(
        rclc_node_init_default(
            &node,
            "esp32_encoder_node",
            "",
            &support
        )
    );


    // ========================================================
    // Telemetry publishers (8 round-robin + vehicle_velocity + imu)
    // ========================================================

    telemetryInitPublishers(&node);


    // ========================================================
    // Executor
    //
    // One handle:
    // cmd_vel subscriber
    // ========================================================

    RCCHECK(
        rclc_executor_init(
            &executor,
            &support.context,
            1,
            &allocator
        )
    );


    // ========================================================
    // cmd_vel subscriber
    // ========================================================

    controlInitSubscription(&node, &executor);


    // ========================================================
    // Initialize encoder history
    // ========================================================

    controlInitEncoderHistory();


    // ========================================================
    // Initialize command watchdog timestamp
    // ========================================================

    last_cmd_ms =
        millis();


    // ========================================================
    // Create tasks
    //
    // ESP32-S3 is dual-core: keep the real-time control loop and
    // the micro-ROS/comm work on separate cores, same pattern as
    // firmware/esp32_low_level_controller.
    // ========================================================

    xTaskCreatePinnedToCore(controlTask,  "control",   4096, NULL, 5, NULL, 1);

    xTaskCreatePinnedToCore(microROSTask, "micro_ros", 8192, NULL, 4, NULL, 0);
}


// ============================================================
// loop()
//
// Unused - all work happens in the FreeRTOS tasks created in
// setup().
// ============================================================

void loop()
{
    vTaskDelay(pdMS_TO_TICKS(1000));
}
