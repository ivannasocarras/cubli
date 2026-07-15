#pragma once

#include "../imu_types.h"

// ------- Accelerometer-only tilt estimation -------
// Estimates orientation purely from the direction of the gravity vector.
// No gyro, no filtering - just atan2 on the accel reading.
// Input: accel reading in g (see imu_accel_counts_to_g).
// Output: angle in radians.
float imu_accel_get_roll(vec3f_t accel_g);
float imu_accel_get_pitch(vec3f_t accel_g);
