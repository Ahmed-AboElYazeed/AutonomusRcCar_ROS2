#include "imu.h"
#include "config.h"

#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

// Adafruit_MPU6050::getEvent() already returns SI units (m/s^2, rad/s)
// that map directly onto ImuSample / sensor_msgs/Imu, so no unit
// conversion here. The MPU6050 has no onboard sensor fusion, so this
// only ever reports raw accel/gyro - no orientation.

static Adafruit_MPU6050 mpu;
static bool imu_ok = false;
static ImuSample latest_sample = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, false };

// FreeRTOS: imuUpdate() is called from controlTask, imuGetLatestSample()
// is called from microROSTask (a different task/core) - same short
// critical-section pattern as encoder_mux/control_mux elsewhere in this
// sketch, needed since ImuSample is a multi-field struct (not a single
// atomic word).
static portMUX_TYPE imu_mux = portMUX_INITIALIZER_UNLOCKED;


void imuInit()
{
    // Explicit casts avoid an overload-resolution ambiguity in some
    // arduino-esp32 core versions' TwoWire::begin(int,int,uint32_t) vs
    // TwoWire::begin(uint8_t,int,int,uint32_t).
    Wire.begin((int)IMU_SDA_PIN, (int)IMU_SCL_PIN, (uint32_t)IMU_I2C_FREQ_HZ);

    imu_ok = mpu.begin(IMU_MPU6050_ADDR, &Wire);

    if (imu_ok)
    {
        mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
        mpu.setGyroRange(MPU6050_RANGE_500_DEG);
        mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
    }
}


void imuUpdate()
{
    if (!imu_ok)
    {
        portENTER_CRITICAL(&imu_mux);
        latest_sample.valid = false;
        portEXIT_CRITICAL(&imu_mux);
        return;
    }

    // I2C read happens outside the lock (only this task ever touches
    // `mpu`, and I2C transactions can take a while - no reason to hold
    // other tasks off the shared struct while that's in flight).
    sensors_event_t accel_event, gyro_event, temp_event;
    mpu.getEvent(&accel_event, &gyro_event, &temp_event);

    ImuSample sample;
    sample.accel_x = accel_event.acceleration.x;
    sample.accel_y = accel_event.acceleration.y;
    sample.accel_z = accel_event.acceleration.z;
    sample.gyro_x = gyro_event.gyro.x;
    sample.gyro_y = gyro_event.gyro.y;
    sample.gyro_z = gyro_event.gyro.z;
    sample.valid = true;

    portENTER_CRITICAL(&imu_mux);
    latest_sample = sample;
    portEXIT_CRITICAL(&imu_mux);
}


ImuSample imuGetLatestSample()
{
    ImuSample sample;
    portENTER_CRITICAL(&imu_mux);
    sample = latest_sample;
    portEXIT_CRITICAL(&imu_mux);
    return sample;
}
