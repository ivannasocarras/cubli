/*
Complementary filter: blends the accelerometer's tilt estimate with
the gyro's integrated estimate. The gyro is accurate over short
timescales but drifts; the accel is drift-free but noisy and only
valid when gravity is the dominant force. Blending the two gets
the best of both.
*/

#include "complementary_filter.h"
#include "imu_accelerometer.h"

void imu_complementary_filter_update(euler_angles_t *state, vec3f_t accel_g, vec3f_t gyro_rads, float dt)
{
    float accel_roll  = imu_accel_get_roll(accel_g);
    float accel_pitch = imu_accel_get_pitch(accel_g);

    // Cutoff-frequency form: alpha -> 1 as dt shrinks relative to tau,
    // so the blend ratio stays consistent even if the loop rate changes.
    float alpha = COMPLEMENTARY_TAU / (COMPLEMENTARY_TAU + dt);

    state->roll  = alpha * (state->roll  + gyro_rads.x * dt) + (1.0f - alpha) * accel_roll;
    state->pitch = alpha * (state->pitch + gyro_rads.y * dt) + (1.0f - alpha) * accel_pitch;

    // No accel reference for yaw - pure gyro integration, will drift.
    state->yaw += gyro_rads.z * dt;
}
