#ifndef IMU_CALIBRATION_H
#define IMU_CALIBRATION_H

#include "esp_err.h"
#include "driver/spi_master.h"
#include "icm20948.h"
#include "imu_types.h"

#define IMU_ACCEL_CAL_SAMPLES     100
#define IMU_GYRO_CAL_SAMPLES         100

#define IMU_ACCEL_SAMPLE_DELAY_MS 20
#define IMU_GYRO_SAMPLE_DELAY_MS     20

// Accelerometer configured for ±8g.
// At ±8g: 4096 raw counts = 1g
// During 6-position calibration, each axis should measure:
// +1g -> +4096 counts
// -1g -> -4096 counts
#define IMU_ACCEL_1G_COUNTS          4096.0f

typedef struct
{
    // Calibrated acceleration model:
    // corrected_accel_counts = scale * raw_counts + bias
    vec3f_t scale;
    vec3f_t bias;
} imu_accel_calibration_t;

typedef struct
{
    // Calibrated gyroscope model:
    // corrected_gyro_counts = raw_gyro_counts - bias
    vec3f_t bias;
} imu_gyro_calibration_t;

// Default calibration:
// scale = 1, bias  = 0
void imu_accel_calibration_set_default(imu_accel_calibration_t *cal);
void imu_gyro_calibration_set_default(imu_gyro_calibration_t *cal);

// ------- 6-position accelerometer calibration -------
// IMU must be placed in six different orientations:
// +X, -X, +Y, -Y, +Z, -Z
esp_err_t imu_calibrate_accelerometer(spi_device_handle_t imu, imu_accel_calibration_t *cal);

// ------- gyroscope calibration -------
// DONT MOVEE
esp_err_t imu_calibrate_gyro(spi_device_handle_t imu, imu_gyro_calibration_t *cal);

// ------- Apply accelerometer/gyroscope calibration to measured values. -------

// Input: measured acceleration
// Output: corrected acceleration
vec3f_t imu_apply_accel_calibration(const imu_accel_calibration_t *cal, vec3f_t measured);
vec3f_t imu_apply_gyro_calibration(const imu_gyro_calibration_t *cal, vec3f_t raw_counts);

#endif