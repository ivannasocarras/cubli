#pragma once

#include "../imu_types.h"
#include "orientation_types.h"

// Algorithm gain, in rad/s: the maximum rate at which the accelerometer can
// pull the orientation estimate toward its idea of "down".
//
// Lowered from 0.1 to 0.01 on 2026-08-23, because 0.1 was what ended the
// balance runs. While balancing, the accelerometer measures the cube's own
// acceleration as well as gravity, so the "down" it reports is not down.
// Logging the fused pitch against a dead-reckoned gyro angle showed the two
// diverging at 1-2 deg/s (R^2 up to 0.94) - enough to consume the whole 2.25
// deg recovery envelope in one to two seconds. The sign varied run to run,
// which is the signature of motion-induced error rather than a fixed
// calibration offset.
//
// Sizing: beta only has to out-correct gyro drift. Measured residual after
// boot calibration is about 0.157 deg/s on the balance axis.
//     beta = 0.1    ->  5.73 deg/s of authority   far more than needed
//     beta = 0.01   ->  0.57 deg/s                 the setting below
//     beta = 0.005  ->  0.29 deg/s
//
// Measured drift, as (fused pitch - dead-reckoned gyro) across balance runs:
//     beta = 0.1     median 1.48 deg/s
//     beta = 0.01    median 0.17
//     beta = 0.005   median 0.25   <- worse, so 0.01 it is
//
// 0.01 is the floor of this lever. Halving beta again stopped reducing drift,
// which means the residual is no longer accelerometer-driven; below 0.01 you
// trade accelerometer pull for uncorrected gyro drift rather than reducing
// the total.
//
// Worth knowing what this bought: drift fell roughly 10x from beta 0.1 to
// 0.01, and mean hold time went 5.0 s -> 6.2 s. Correlation between |drift|
// and hold time across 23 runs is only -0.40. Drift contributes to ending a
// run but is NOT the limiter - the 2.25 deg recovery envelope is, and that is
// set by motor torque, not by anything in this file.
#define MADGWICK_BETA   0.01f

// Acquisition gain, used for the first MADGWICK_ACQUIRE_MS after start.
//
// The quaternion is seeded to identity - "perfectly level" - but this cube
// boots on its edge at ~43 deg of pitch, or lying on a face. The filter has to
// ACQUIRE that attitude before the estimate means anything, and acquisition
// runs at beta:
//     beta = 0.1   ->  5.73 deg/s  ->  ~16 s to cover 90 deg
//     beta = 0.01  ->  0.57 deg/s  ->  ~157 s
// Running the flight gain from boot would leave two and a half minutes of
// meaningless orientation, which breaks CAPTURE and every engage attempt.
//
// So: acquire fast, then trust the gyro. The schedule is convention-agnostic,
// unlike seeding the quaternion from the accelerometer, which would need this
// file and madgwick_to_euler to agree on an Euler convention.
// 0.5 rad/s = 28.6 deg/s, so a worst-case 90 deg acquisition needs ~3.1 s.
// 4000 ms left almost no margin - the 2026-08-23 boot was still 40 deg out
// when the handover fired. 6000 gives roughly 2x.
#define MADGWICK_BETA_ACQUIRE   0.5f
#define MADGWICK_ACQUIRE_MS     6000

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

// Sets the algorithm gain. Callers use this to run MADGWICK_BETA_ACQUIRE while
// the filter settles onto the true attitude, then drop to MADGWICK_BETA for
// flight. Defaults to MADGWICK_BETA_ACQUIRE.
void madgwick_set_beta(float beta);

// Converts the quaternion state into roll/pitch/yaw (radians).
// This is the one place atan2/asin appear in this file - they're
// inherent to quaternion -> Euler conversion, not part of the filter.
euler_angles_t madgwick_to_euler(quaternion_t q);
