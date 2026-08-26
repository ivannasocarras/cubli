/*
Madgwick AHRS filter (IMU-only: gyro + accelerometer, no
magnetometer). Maintains orientation as a quaternion instead of
Euler angles to avoid gimbal lock.

Each update:
  1. Predict - integrate the gyro's angular rate into the quaternion.
  2. Correct - gradient descent step that nudges the quaternion so the
     gravity direction it predicts lines up with the measured accel
     direction.
Both steps are pure quaternion/vector algebra - no atan2 here.
*/

#include "madgwick.h"

#include <math.h>

// Starts at the acquisition gain so a cold boot converges in seconds rather
// than minutes; orientation_task drops it to MADGWICK_BETA once settled.
static float s_beta = MADGWICK_BETA_ACQUIRE;

void madgwick_set_beta(float beta)
{
    s_beta = beta;
}

void madgwick_update(quaternion_t *q, vec3f_t gyro_rads, vec3f_t accel_g, float dt)
{
    float q0 = q->w, q1 = q->x, q2 = q->y, q3 = q->z;

    // Rate of change of quaternion from gyroscope (prediction step).
    float qDot1 = 0.5f * (-q1 * gyro_rads.x - q2 * gyro_rads.y - q3 * gyro_rads.z);
    float qDot2 = 0.5f * ( q0 * gyro_rads.x + q2 * gyro_rads.z - q3 * gyro_rads.y);
    float qDot3 = 0.5f * ( q0 * gyro_rads.y - q1 * gyro_rads.z + q3 * gyro_rads.x);
    float qDot4 = 0.5f * ( q0 * gyro_rads.z + q1 * gyro_rads.y - q2 * gyro_rads.x);

    // Only correct with accel if the reading is non-zero (avoids
    // dividing by zero during normalization).
    if (!(accel_g.x == 0.0f && accel_g.y == 0.0f && accel_g.z == 0.0f))
    {
        // Normalize accel to a pure direction vector.
        float recip_norm = 1.0f / sqrtf(accel_g.x * accel_g.x + accel_g.y * accel_g.y + accel_g.z * accel_g.z);
        float ax = accel_g.x * recip_norm;
        float ay = accel_g.y * recip_norm;
        float az = accel_g.z * recip_norm;

        // Auxiliary variables to avoid repeated arithmetic.
        float _2q0 = 2.0f * q0;
        float _2q1 = 2.0f * q1;
        float _2q2 = 2.0f * q2;
        float _2q3 = 2.0f * q3;
        float _4q0 = 4.0f * q0;
        float _4q1 = 4.0f * q1;
        float _4q2 = 4.0f * q2;
        float _8q1 = 8.0f * q1;
        float _8q2 = 8.0f * q2;
        float q0q0 = q0 * q0;
        float q1q1 = q1 * q1;
        float q2q2 = q2 * q2;
        float q3q3 = q3 * q3;

        // Gradient descent step: derivative of the error between the
        // measured gravity direction and the gravity direction that q
        // predicts, decreasing along the direction that shrinks it.
        float s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
        float s1 = _4q1 * q3q3 - _2q3 * ax + 4.0f * q0q0 * q1 - _2q0 * ay - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;
        float s2 = 4.0f * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;
        float s3 = 4.0f * q1q1 * q3 - _2q1 * ax + 4.0f * q2q2 * q3 - _2q2 * ay;

        // Normalize the step vector, then blend it into the gyro
        // prediction, scaled by the algorithm gain.
        recip_norm = 1.0f / sqrtf(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
        qDot1 -= s_beta * (s0 * recip_norm);
        qDot2 -= s_beta * (s1 * recip_norm);
        qDot3 -= s_beta * (s2 * recip_norm);
        qDot4 -= s_beta * (s3 * recip_norm);
    }

    // Integrate to get the new quaternion.
    q0 += qDot1 * dt;
    q1 += qDot2 * dt;
    q2 += qDot3 * dt;
    q3 += qDot4 * dt;

    // Normalize - integration drifts the quaternion off the unit
    // sphere over time; this keeps it a valid rotation.
    float recip_norm = 1.0f / sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    q->w = q0 * recip_norm;
    q->x = q1 * recip_norm;
    q->y = q2 * recip_norm;
    q->z = q3 * recip_norm;
}

euler_angles_t madgwick_to_euler(quaternion_t q)
{
    euler_angles_t e;

    e.roll = atan2f(2.0f * (q.w * q.x + q.y * q.z),
                     1.0f - 2.0f * (q.x * q.x + q.y * q.y));

    float sin_pitch = 2.0f * (q.w * q.y - q.z * q.x);
    if (sin_pitch > 1.0f)  sin_pitch = 1.0f;
    if (sin_pitch < -1.0f) sin_pitch = -1.0f;
    e.pitch = asinf(sin_pitch);

    e.yaw = atan2f(2.0f * (q.w * q.z + q.x * q.y),
                    1.0f - 2.0f * (q.y * q.y + q.z * q.z));

    return e;
}
