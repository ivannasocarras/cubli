/*
Converts calibrated IMU counts into physical units:
accel counts -> g -> m/s^2
gyro counts  -> deg/s -> rad/s
*/

#include "imu_unit_conversion.h"
#include "imu_calibration.h"

vec3f_t imu_accel_counts_to_g(vec3f_t counts)
{
    vec3f_t g;

    g.x = counts.x / IMU_ACCEL_1G_COUNTS;
    g.y = counts.y / IMU_ACCEL_1G_COUNTS;
    g.z = counts.z / IMU_ACCEL_1G_COUNTS;

    return g;
}

vec3f_t imu_accel_g_to_mps2(vec3f_t g)
{
    vec3f_t mps2;

    mps2.x = g.x * IMU_STANDARD_GRAVITY_MPS2;
    mps2.y = g.y * IMU_STANDARD_GRAVITY_MPS2;
    mps2.z = g.z * IMU_STANDARD_GRAVITY_MPS2;

    return mps2;
}

vec3f_t imu_gyro_counts_to_dps(vec3f_t counts)
{
    vec3f_t dps;

    dps.x = counts.x / IMU_GYRO_SENSITIVITY_LSB_PER_DPS;
    dps.y = counts.y / IMU_GYRO_SENSITIVITY_LSB_PER_DPS;
    dps.z = counts.z / IMU_GYRO_SENSITIVITY_LSB_PER_DPS;

    return dps;
}

vec3f_t imu_gyro_dps_to_rads(vec3f_t dps)
{
    vec3f_t rads;

    rads.x = dps.x * IMU_DEG_TO_RAD;
    rads.y = dps.y * IMU_DEG_TO_RAD;
    rads.z = dps.z * IMU_DEG_TO_RAD;

    return rads;
}
