#pragma once

#include <stdbool.h>

#include "imu_types.h"
#include "orientation/orientation_types.h"

// ------- Two-axis tilt sensing for balancing on a VERTEX -------
// Turns the fused quaternion and the gyro into the state the corner LQR in
// cubli_LQR_controller/corner_balance_model.m was designed against:
//
//     theta     = [theta1, theta2]    tilt off the balance point [rad]
//     theta_dot = [rate1,  rate2]     tilt rate [rad/s]
//
// resolved on the model's tilt axes xp and yp. No Euler angles anywhere: a
// cube standing on a corner is nowhere near a clean roll/pitch/yaw
// configuration, and the edge build only got away with euler.pitch because
// its tilt axis happened to line up with one.
//
// Pure functions, no hardware or RTOS: the rock-test mode, the future corner
// balance task and the host-side unit test (tools/test_corner_tilt.c) all
// call the same code.
//
// ---- How it works ----
// "Up" in sensor coordinates is read straight out of the quaternion, using
// the SAME expression Madgwick's correction step uses for predicted gravity
// (madgwick.c), so this file and the filter cannot disagree about which way
// is up. The balance reference is that up-vector, measured while the cube is
// held balanced on its corner and stored in NVS.
//
// A small body rotation phi (sensor frame) moves up as u = u_ref - phi x u_ref,
// so the tilt is recovered as phi_perp = u x u_ref (made exact at any angle
// with atan2). Its rate is the gyro's component in the tilt plane. Both are
// then resolved on xp, yp.
//
// ---- The tilt frame ----
// The model defines, in WHEEL coordinates (ex, ey, ez = wheel X, Y, Z spin
// axes, positive the way a positive speed command spins them):
//     zp = ( 1, 1, 1)/sqrt(3)   up
//     xp = ( 1,-1, 0)/sqrt(2)
//     yp = ( 1, 1,-2)/sqrt(6)
// Two real-world corrections are applied when the frame is built:
//
//  1. WHICH CORNER. The model assumes up = (+,+,+) in wheel coordinates, but
//     the cube has 8 corners. For whichever one the reference was captured
//     on, wheel_sign[i] = sign(e_i . up_ref) records the wheels pointing
//     downhill. The controller works in "signed" wheel coordinates
//     e'_i = sign_i * e_i, where up is always (+,+,+) and the model's gain
//     applies unchanged - the balance task multiplies wheel i's command AND
//     measured speed by wheel_sign[i] at the actuator boundary. Nothing here
//     needs the frame to be right-handed: the model only uses dot products.
//
//  2. WHERE THE CoM ACTUALLY IS. The measured up-vector is not exactly the
//     ideal diagonal (the edge balance point was 43.1 deg, not 45, from the
//     battery/PCB offset). zp is taken as the MEASURED up, and xp, yp are the
//     ideal directions projected into the plane perpendicular to it, so tilt
//     is measured from where the cube truly balances.

// Wheel spin axes in the IMU (sensor) frame, positive the way a POSITIVE
// speed command spins the wheel - after the encoder negation balance_task.c
// applies, so commanded and measured speed agree in sign.
//
// MEASURED 2026-09-28 with CUBLI_MODE_WHEEL_AXIS (motor/wheel_axis_test.h):
// the cube flat on a turntable, each wheel kicked both ways, the body's
// reaction read off the gyro. Every wheel agreed from both kick directions,
// and re-deriving it from the log with tools/fit_wheel_axis.py gives the same
// answer (log.cubli_firmware.20260928203141.txt).
//
// Wheel X came out along +IMU y, which is an independent confirmation: the
// edge build balanced about pitch with rate +gyro.y using wheel X, and a
// reaction wheel can only torque about its own spin axis.
//
// The triple is LEFT-handed (det = -1). That is fine and not a mistake: a
// wheel's "positive" direction is whichever way a positive speed command
// spins it, and nothing here or in the corner model uses a cross product -
// only dot products - so handedness never enters.
//
// What depends on these, and what does not:
//   - The rock test (corner_rock_test.c) does NOT depend on them. It checks
//     that the tilt angles and tilt rates agree with each other, which holds
//     in any frame. Only its plausibility gate uses these, and that gate only
//     needs each wheel to lie along SOME IMU axis.
//   - The controller DOES depend on them: a wrong permutation or sign swaps
//     columns of the gain matrix and the cube is driven over instead of
//     caught.
#define CORNER_WHEEL_AXIS_X_IMU   { +0.0f, +1.0f, +0.0f }   // MEASURED: +IMU y
#define CORNER_WHEEL_AXIS_Y_IMU   { +0.0f, +0.0f, +1.0f }   // MEASURED: +IMU z
#define CORNER_WHEEL_AXIS_Z_IMU   { -1.0f, +0.0f, +0.0f }   // MEASURED: -IMU x

typedef struct
{
    vec3f_t zp;             // measured up at balance (unit, sensor frame)
    vec3f_t xp;             // tilt axis 1 (unit, sensor frame, perp to zp)
    vec3f_t yp;             // tilt axis 2 (unit, sensor frame, perp to zp, xp)
    float   wheel_sign[3];  // +1/-1 per wheel X, Y, Z: see "WHICH CORNER"
} corner_tilt_frame_t;

typedef struct
{
    float theta[2];         // tilt about xp, yp [rad]
    float theta_dot[2];     // tilt rate about xp, yp [rad/s]
    float tilt_rad;         // total tilt magnitude, for the cutoff trip
} corner_tilt_t;

// World up in sensor coordinates, from the filter's quaternion. Unit length
// for a unit quaternion.
vec3f_t corner_tilt_up_from_quat(quaternion_t q);

// True if up looks like the cube is standing on a CORNER: every wheel axis
// sits near 54.7 deg from up (|e_i . up| ~ 0.577). Rejects lying on a face
// (one component ~1) and standing on an edge (one component ~0). Only needs
// the wheel axes to be along IMU axes; permutation and sign do not matter.
bool corner_tilt_is_corner_pose(vec3f_t up);

// |e_i . up| per wheel axis, the raw numbers behind that test. Printing these
// is the fastest way to see what the cube is actually resting on:
//   corner ~ (0.58, 0.58, 0.58)      edge ~ (0.71, 0.71, 0.00)
//   face   ~ (1.00, 0.00, 0.00)
void corner_tilt_pose_cosines(vec3f_t up, float out[3]);

// One word for what the pose looks like: "CORNER", "EDGE", "FACE" or
// "between" - for operator-facing logs, never for gating.
const char *corner_tilt_pose_name(vec3f_t up);

// Builds the tilt frame around a measured balance up-vector. Returns false if
// up_ref is not a plausible corner pose.
bool corner_tilt_frame_build(vec3f_t up_ref, corner_tilt_frame_t *frame);

// The controller's tilt state from the current up-vector and gyro, both in
// the sensor frame and from the same orientation_task update.
corner_tilt_t corner_tilt_compute(const corner_tilt_frame_t *frame,
                                  vec3f_t up, vec3f_t gyro_rads);
