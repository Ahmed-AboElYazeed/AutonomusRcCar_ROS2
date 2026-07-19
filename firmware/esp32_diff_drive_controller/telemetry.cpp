#include "telemetry.h"

#include <string.h>

#include <rclc/rclc.h>

#include <std_msgs/msg/int32.h>
#include <std_msgs/msg/float32.h>
#include <geometry_msgs/msg/twist.h>
#include <sensor_msgs/msg/imu.h>

#include "config.h"
#include "encoder.h"
#include "control.h"
#include "imu.h"
#include "ros_error.h"

// ============================================================
// Left publishers
// ============================================================

static rcl_publisher_t left_target_publisher;
static rcl_publisher_t left_measured_publisher;
static rcl_publisher_t left_pwm_publisher;


// ============================================================
// Right publishers
// ============================================================

static rcl_publisher_t right_target_publisher;
static rcl_publisher_t right_measured_publisher;
static rcl_publisher_t right_pwm_publisher;


// ============================================================
// Encoder publishers
// ============================================================

static rcl_publisher_t left_encoder_publisher;
static rcl_publisher_t right_encoder_publisher;


// ============================================================
// Vehicle velocity publisher (new)
// ============================================================

static rcl_publisher_t vehicle_velocity_publisher;


// ============================================================
// IMU publisher (new)
// ============================================================

static rcl_publisher_t imu_publisher;


// ============================================================
// Left ROS messages
// ============================================================

static std_msgs__msg__Float32 left_target_msg;
static std_msgs__msg__Float32 left_measured_msg;
static std_msgs__msg__Int32 left_pwm_msg;


// ============================================================
// Right ROS messages
// ============================================================

static std_msgs__msg__Float32 right_target_msg;
static std_msgs__msg__Float32 right_measured_msg;
static std_msgs__msg__Int32 right_pwm_msg;


// ============================================================
// Encoder ROS messages
// ============================================================

static std_msgs__msg__Int32 left_encoder_msg;
static std_msgs__msg__Int32 right_encoder_msg;


// ============================================================
// Vehicle velocity message (new)
// ============================================================

static geometry_msgs__msg__Twist vehicle_velocity_msg;


// ============================================================
// IMU message (new)
// ============================================================

static sensor_msgs__msg__Imu imu_msg;


// ============================================================
// Telemetry phase
// ============================================================

// Phase 0 = left target
// Phase 1 = left measured
// Phase 2 = left PWM
//
// Phase 3 = right target
// Phase 4 = right measured
// Phase 5 = right PWM
//
// Phase 6 = left ticks
// Phase 7 = right ticks

static uint8_t telemetry_phase = 0;


// ============================================================
// Create all telemetry publishers
// ============================================================

void telemetryInitPublishers(rcl_node_t *node)
{
    // ========================================================
    // Left target publisher
    // ========================================================

    RCCHECK(
        rclc_publisher_init_best_effort(
            &left_target_publisher,
            node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(
                std_msgs,
                msg,
                Float32
            ),
            "/control/left_target_rad_s"
        )
    );


    // ========================================================
    // Left measured publisher
    // ========================================================

    RCCHECK(
        rclc_publisher_init_best_effort(
            &left_measured_publisher,
            node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(
                std_msgs,
                msg,
                Float32
            ),
            "/control/left_measured_rad_s"
        )
    );


    // ========================================================
    // Left PWM publisher
    // ========================================================

    RCCHECK(
        rclc_publisher_init_best_effort(
            &left_pwm_publisher,
            node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(
                std_msgs,
                msg,
                Int32
            ),
            "/control/left_pwm"
        )
    );


    // ========================================================
    // Right target publisher
    // ========================================================

    RCCHECK(
        rclc_publisher_init_best_effort(
            &right_target_publisher,
            node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(
                std_msgs,
                msg,
                Float32
            ),
            "/control/right_target_rad_s"
        )
    );


    // ========================================================
    // Right measured publisher
    // ========================================================

    RCCHECK(
        rclc_publisher_init_best_effort(
            &right_measured_publisher,
            node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(
                std_msgs,
                msg,
                Float32
            ),
            "/control/right_measured_rad_s"
        )
    );


    // ========================================================
    // Right PWM publisher
    // ========================================================

    RCCHECK(
        rclc_publisher_init_best_effort(
            &right_pwm_publisher,
            node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(
                std_msgs,
                msg,
                Int32
            ),
            "/control/right_pwm"
        )
    );


    // ========================================================
    // Left encoder publisher
    // ========================================================

    RCCHECK(
        rclc_publisher_init_best_effort(
            &left_encoder_publisher,
            node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(
                std_msgs,
                msg,
                Int32
            ),
            "/encoder/left_ticks"
        )
    );


    // ========================================================
    // Right encoder publisher
    // ========================================================

    RCCHECK(
        rclc_publisher_init_best_effort(
            &right_encoder_publisher,
            node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(
                std_msgs,
                msg,
                Int32
            ),
            "/encoder/right_ticks"
        )
    );


    // ========================================================
    // Vehicle velocity publisher (new)
    // ========================================================

    RCCHECK(
        rclc_publisher_init_best_effort(
            &vehicle_velocity_publisher,
            node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(
                geometry_msgs,
                msg,
                Twist
            ),
            "/vehicle_velocity"
        )
    );


    // ========================================================
    // IMU publisher (new)
    // ========================================================

    RCCHECK(
        rclc_publisher_init_best_effort(
            &imu_publisher,
            node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(
                sensor_msgs,
                msg,
                Imu
            ),
            "/imu/data"
        )
    );


    // frame_id set once here (fixed string, no per-publish allocation).

    imu_msg.header.frame_id.data = (char *)"imu_link";
    imu_msg.header.frame_id.size = strlen("imu_link");
    imu_msg.header.frame_id.capacity = imu_msg.header.frame_id.size + 1;

    // MPU6050 has no onboard sensor fusion - mark orientation unknown
    // per REP-145 (negative covariance[0]). Left this way permanently;
    // robot_localization on the Pi handles orientation via its EKF
    // using the raw gyro/accel instead.

    imu_msg.orientation_covariance[0] = -1.0;
}


// ============================================================
// Publish one telemetry topic
// ============================================================

void telemetryPublishStep()
{
    // Single mutex-protected read for whichever phase needs control
    // state this call (phases 0-5) - controlTask is a different
    // task/core than this one (microROSTask), see control.h.

    ControlSnapshot snap = controlGetSnapshot();


    // ========================================================
    // Phase 0
    // Left target
    // ========================================================

    if (telemetry_phase == 0)
    {
        left_target_msg.data =
            snap.target_left_rad_s;


        RCSOFTCHECK(
            rcl_publish(
                &left_target_publisher,
                &left_target_msg,
                NULL
            )
        );
    }


    // ========================================================
    // Phase 1
    // Left measured
    // ========================================================

    else if (telemetry_phase == 1)
    {
        left_measured_msg.data =
            snap.measured_left_rad_s;


        RCSOFTCHECK(
            rcl_publish(
                &left_measured_publisher,
                &left_measured_msg,
                NULL
            )
        );
    }


    // ========================================================
    // Phase 2
    // Left PWM
    // ========================================================

    else if (telemetry_phase == 2)
    {
        left_pwm_msg.data =
            snap.left_pwm_command;


        RCSOFTCHECK(
            rcl_publish(
                &left_pwm_publisher,
                &left_pwm_msg,
                NULL
            )
        );
    }


    // ========================================================
    // Phase 3
    // Right target
    // ========================================================

    else if (telemetry_phase == 3)
    {
        right_target_msg.data =
            snap.target_right_rad_s;


        RCSOFTCHECK(
            rcl_publish(
                &right_target_publisher,
                &right_target_msg,
                NULL
            )
        );
    }


    // ========================================================
    // Phase 4
    // Right measured
    // ========================================================

    else if (telemetry_phase == 4)
    {
        right_measured_msg.data =
            snap.measured_right_rad_s;


        RCSOFTCHECK(
            rcl_publish(
                &right_measured_publisher,
                &right_measured_msg,
                NULL
            )
        );
    }


    // ========================================================
    // Phase 5
    // Right PWM
    // ========================================================

    else if (telemetry_phase == 5)
    {
        right_pwm_msg.data =
            snap.right_pwm_command;


        RCSOFTCHECK(
            rcl_publish(
                &right_pwm_publisher,
                &right_pwm_msg,
                NULL
            )
        );
    }


    // ========================================================
    // Phase 6
    // Left encoder
    // ========================================================

    else if (telemetry_phase == 6)
    {
        int32_t left_copy;


        portENTER_CRITICAL(&encoder_mux);


        left_copy =
            left_ticks;


        portEXIT_CRITICAL(&encoder_mux);


        left_encoder_msg.data =
            left_copy;


        RCSOFTCHECK(
            rcl_publish(
                &left_encoder_publisher,
                &left_encoder_msg,
                NULL
            )
        );
    }


    // ========================================================
    // Phase 7
    // Right encoder
    // ========================================================

    else
    {
        int32_t right_copy;


        portENTER_CRITICAL(&encoder_mux);


        right_copy =
            right_ticks;


        portEXIT_CRITICAL(&encoder_mux);


        right_encoder_msg.data =
            right_copy;


        RCSOFTCHECK(
            rcl_publish(
                &right_encoder_publisher,
                &right_encoder_msg,
                NULL
            )
        );
    }


    // Move to next telemetry topic.

    telemetry_phase++;


    if (telemetry_phase >= 8)
    {
        telemetry_phase = 0;
    }
}


// ============================================================
// Publish the measured vehicle velocity
// ============================================================

// Standard differential-drive forward kinematics, same formula as
// the main esp32_low_level_controller firmware's computeBodyVelocity():
//
//   linear.x  = (measured_left_rad_s + measured_right_rad_s) / 2 * WHEEL_RADIUS
//   angular.z = (measured_right_rad_s - measured_left_rad_s) * WHEEL_RADIUS / WHEEL_SEPARATION

void telemetryPublishVehicleVelocity()
{
    // controlTask is a different task/core than this one
    // (microROSTask) - go through the mutex-protected snapshot,
    // not the raw externs.

    ControlSnapshot snap = controlGetSnapshot();

    float linear_x =
        (
            (snap.measured_left_rad_s + snap.measured_right_rad_s) *
            0.5f
        )
        *
        WHEEL_RADIUS;


    float angular_z =
        (
            (snap.measured_right_rad_s - snap.measured_left_rad_s) *
            WHEEL_RADIUS
        )
        /
        WHEEL_SEPARATION;


    vehicle_velocity_msg.linear.x = linear_x;
    vehicle_velocity_msg.linear.y = 0.0;
    vehicle_velocity_msg.linear.z = 0.0;

    vehicle_velocity_msg.angular.x = 0.0;
    vehicle_velocity_msg.angular.y = 0.0;
    vehicle_velocity_msg.angular.z = angular_z;


    RCSOFTCHECK(
        rcl_publish(
            &vehicle_velocity_publisher,
            &vehicle_velocity_msg,
            NULL
        )
    );
}


// ============================================================
// Publish the latest IMU sample
// ============================================================

void telemetryPublishImu()
{
    ImuSample sample =
        imuGetLatestSample();


    if (!sample.valid)
    {
        return;
    }


    imu_msg.linear_acceleration.x = sample.accel_x;
    imu_msg.linear_acceleration.y = sample.accel_y;
    imu_msg.linear_acceleration.z = sample.accel_z;

    imu_msg.angular_velocity.x = sample.gyro_x;
    imu_msg.angular_velocity.y = sample.gyro_y;
    imu_msg.angular_velocity.z = sample.gyro_z;


    RCSOFTCHECK(
        rcl_publish(
            &imu_publisher,
            &imu_msg,
            NULL
        )
    );
}
