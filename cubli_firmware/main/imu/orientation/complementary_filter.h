#pragma once

#include "../imu_types.h"
#include "orientation_types.h"

// Filter time constant (seconds). Controls the crossover between
// trusting the gyro (short-term) and trusting the accel (long-term):
// alpha = tau / (tau + dt), applied to the gyro side of the blend.
// Larger tau -> trust gyro longer / correct drift more slowly.
#define COMPLEMENTARY_TAU   0.5f

// ------- Complementary filter -------
// Fuses the gyro's short-term (integrated) estimate with the accel's
// long-term (absolute, but noisy/jerky) estimate to get roll/pitch
// without unbounded gyro drift.
// Yaw has no accel reference (gravity can't observe rotation about
// the vertical axis), so it stays pure gyro integration here.
// Input: accel in g, gyro in rad/s, dt in seconds. Output: radians.
void imu_complementary_filter_update(euler_angles_t *state, vec3f_t accel_g, vec3f_t gyro_rads, float dt);
