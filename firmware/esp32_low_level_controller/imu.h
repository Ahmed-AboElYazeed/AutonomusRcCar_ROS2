#pragma once
#include <Arduino.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

// IMU sample, already in SI units matching sensor_msgs/Imu conventions.
struct ImuSample {
    float accel_x, accel_y, accel_z;   // m/s^2
    float gyro_x, gyro_y, gyro_z;      // rad/s
    float orientation_w, orientation_x, orientation_y, orientation_z; // identity: MPU6050 has no onboard fusion
    bool orientation_valid;
};

// Thin wrapper around Adafruit_MPU6050 so the rest of the firmware stays
// decoupled from the specific IMU driver/library in use.
class ImuSensor {
public:
    bool begin();
    bool readSample(ImuSample& sample);

private:
    Adafruit_MPU6050 mpu_;
};
