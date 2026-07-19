#pragma once

// ============================================================
// MPU6050 IMU, already in SI units (m/s^2, rad/s) matching
// sensor_msgs/Imu conventions.
// ============================================================

struct ImuSample
{
    float accel_x, accel_y, accel_z;
    float gyro_x, gyro_y, gyro_z;
    bool valid;
};


// ============================================================
// Initialize I2C + the MPU6050. Safe to call even if the sensor
// isn't wired up yet - imuUpdate()/imuGetLatestSample() will just
// report valid=false.
// ============================================================

void imuInit();


// ============================================================
// Read one sample from the sensor into internal state. Call at a
// steady rate (e.g. from the same 50 Hz control step as the rest
// of the loop).
// ============================================================

void imuUpdate();


// ============================================================
// Most recent sample (by value - small struct).
// ============================================================

ImuSample imuGetLatestSample();
