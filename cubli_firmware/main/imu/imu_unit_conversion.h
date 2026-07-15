#pragma once

#include "imu_types.h"

// Sensitivity of the ICM20948 at the full-scale ranges configured in
// icm20948_init() (see icm20948.c: ACCEL_FS_SEL=10 -> +-8g, GYRO_FS_SEL=11 -> +-2000dps).
// Accel sensitivity is shared with imu_calibration.h's IMU_ACCEL_1G_COUNTS.
#define IMU_GYRO_SENSITIVITY_LSB_PER_DPS   16.4f

#define IMU_STANDARD_GRAVITY_MPS2          9.80665f
#define IMU_DEG_TO_RAD                     0.017453293f

// ------- Accelerometer -------
// Input: calibrated accel counts (see imu_apply_accel_calibration)
vec3f_t imu_accel_counts_to_g(vec3f_t counts);
vec3f_t imu_accel_g_to_mps2(vec3f_t g);

// ------- Gyroscope -------
// Input: calibrated gyro counts (see imu_apply_gyro_calibration)
vec3f_t imu_gyro_counts_to_dps(vec3f_t counts);
vec3f_t imu_gyro_dps_to_rads(vec3f_t dps);
