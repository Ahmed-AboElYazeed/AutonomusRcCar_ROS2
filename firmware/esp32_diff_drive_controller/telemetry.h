#pragma once

#include <rcl/rcl.h>

// ============================================================
// Create all telemetry publishers (8 round-robin topics +
// vehicle_velocity + imu). Called once from setup().
// ============================================================

void telemetryInitPublishers(rcl_node_t *node);


// ============================================================
// Publish one telemetry topic per call, round-robin over 8
// phases (unchanged from the original single-file version).
// ============================================================

void telemetryPublishStep();


// ============================================================
// Publish the measured vehicle linear/angular velocity
// (geometry_msgs/Twist on /vehicle_velocity), computed from the
// current measured_left_rad_s / measured_right_rad_s via standard
// differential-drive forward kinematics. Called every control
// step (50 Hz), independent of the slower round-robin above.
// ============================================================

void telemetryPublishVehicleVelocity();


// ============================================================
// Publish the latest IMU sample (sensor_msgs/Imu on /imu/data),
// using imuGetLatestSample() from imu.h. Called every control
// step (50 Hz), same as telemetryPublishVehicleVelocity(). No-op
// (publishes zeros with orientation_covariance[0] left at -1) if
// the sensor was never found - see imu.h.
// ============================================================

void telemetryPublishImu();
