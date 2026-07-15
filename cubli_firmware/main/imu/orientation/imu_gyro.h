#pragma once

#include "../imu_types.h"
#include "orientation_types.h"

// ------- Gyro-only orientation estimate (dead-reckoning integration) -------
// No accel, no correction - this drifts over time from integration
// error and gyro bias. Caller owns the running angle state and passes
// it in every call; imu_gyro_update() advances it by one time step.
// Input: gyro reading in rad/s (see imu_gyro_counts_to_dps + imu_gyro_dps_to_rads), dt in seconds.
void imu_gyro_update(euler_angles_t *state, vec3f_t gyro_rads, float dt);

// Output: angle in radians.
float imu_gyro_get_roll(euler_angles_t state);
float imu_gyro_get_pitch(euler_angles_t state);
float imu_gyro_get_yaw(euler_angles_t state);
