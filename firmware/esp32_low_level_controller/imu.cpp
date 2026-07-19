#include "imu.h"
#include "config.h"
#include <Wire.h>

// MPU6050 via Adafruit_MPU6050 (+ Adafruit_Sensor, Adafruit_BusIO deps).
// Adafruit_MPU6050::getEvent() already returns SI units (m/s^2, rad/s) that
// map directly onto ImuSample / sensor_msgs/Imu, so no unit conversion here.
// The MPU6050 has no onboard sensor fusion, so orientation is left invalid;
// robot_localization on the Pi handles orientation via the EKF instead.

bool ImuSensor::begin() {
    // Explicit casts avoid an overload-resolution ambiguity in some
    // arduino-esp32 core versions' TwoWire::begin(int,int,uint32_t) vs
    // TwoWire::begin(uint8_t,int,int,uint32_t).
    Wire.begin((int)IMU_I2C_SDA_PIN, (int)IMU_I2C_SCL_PIN, (uint32_t)IMU_I2C_FREQ_HZ);

    if (!mpu_.begin(IMU_MPU6050_ADDR, &Wire)) {
        return false; // MPU6050 not found on the bus - check wiring/address
    }

    mpu_.setAccelerometerRange(MPU6050_RANGE_8_G);
    mpu_.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu_.setFilterBandwidth(MPU6050_BAND_21_HZ);
    return true;
}

bool ImuSensor::readSample(ImuSample& sample) {
    sensors_event_t accel_event, gyro_event, temp_event;
    mpu_.getEvent(&accel_event, &gyro_event, &temp_event);

    sample.accel_x = accel_event.acceleration.x;
    sample.accel_y = accel_event.acceleration.y;
    sample.accel_z = accel_event.acceleration.z;
    sample.gyro_x = gyro_event.gyro.x;
    sample.gyro_y = gyro_event.gyro.y;
    sample.gyro_z = gyro_event.gyro.z;

    sample.orientation_valid = false;
    sample.orientation_w = 1.0f;
    sample.orientation_x = 0.0f;
    sample.orientation_y = 0.0f;
    sample.orientation_z = 0.0f;
    return true;
}
