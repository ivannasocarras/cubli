/*
Accelerometer-only orientation estimate.
Uses atan2 on the gravity vector direction to get roll/pitch.
Cannot estimate yaw (since gravity gives no information about rotation
about the vertical axis), and is not usable while accelerating,
it assumes the only force on the IMU is gravity.
*/

#include "imu_accelerometer.h"

#include <math.h>

// Rotation about the X axis.
// Found from how gravity splits between the Y and Z axes.
float imu_accel_get_roll(vec3f_t accel_g)
{
    return atan2f(accel_g.y, accel_g.z);
}

// Rotation about the Y axis.
// Found from how gravity splits between the X axis and the Y/Z plane.
float imu_accel_get_pitch(vec3f_t accel_g)
{
    return atan2f(-accel_g.x, sqrtf(accel_g.y * accel_g.y + accel_g.z * accel_g.z));
}
