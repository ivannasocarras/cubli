#pragma once

#include "../imu_types.h"
#include "orientation_types.h"

// Algorithm gain. Larger beta -> faster convergence / more accel
// correction, at the cost of trusting the gyro less. Tune based on
// expected gyro measurement error (see Madgwick's paper).
#define MADGWICK_BETA   0.1f

// ------- Madgwick AHRS (gyro + accel, no magnetometer) -------
// Maintains orientation as a quaternion. The gyro drives a prediction
// step (integration); the accel drives a gradient-descent correction
// step toward the measured gravity direction - pure quaternion/vector
// math, no atan2 involved.
// Caller owns the quaternion state; initialize it to identity
// {1, 0, 0, 0} before the first call.
// Input: gyro in rad/s, accel in g (only the direction is used -
// magnitude is normalized internally, so any consistent unit works).
void madgwick_update(quaternion_t *q, vec3f_t gyro_rads, vec3f_t accel_g, float dt);

// Converts the quaternion state into roll/pitch/yaw (radians).
// This is the one place atan2/asin appear in this file - they're
// inherent to quaternion -> Euler conversion, not part of the filter.
euler_angles_t madgwick_to_euler(quaternion_t q);
