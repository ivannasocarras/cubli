/*
Gyro-only orientation estimate.
Integrates angular rate over time (angle += rate * dt). Accurate
short-term, but drifts long-term since any bias or noise in the
gyro reading accumulates unbounded - there is no correction here.
*/

#include "imu_gyro.h"

void imu_gyro_update(euler_angles_t *state, vec3f_t gyro_rads, float dt)
{
    state->roll  += gyro_rads.x * dt;
    state->pitch += gyro_rads.y * dt;
    state->yaw   += gyro_rads.z * dt;
}

float imu_gyro_get_roll(euler_angles_t state)
{
    return state.roll;
}

float imu_gyro_get_pitch(euler_angles_t state)
{
    return state.pitch;
}

float imu_gyro_get_yaw(euler_angles_t state)
{
    return state.yaw;
}
