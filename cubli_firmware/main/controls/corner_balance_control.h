#pragma once

#include <stdbool.h>

// ------- The corner (vertex) balancing control law, as a pure function -------
// Three reaction wheels, two tilt axes. Separated from corner_balance_task.c
// for the same reason balance_control.h is: the 200 Hz task and a PIL harness
// must run the IDENTICAL code, not two copies that drift apart.
//
// No hardware, no RTOS, no hidden state: the only state carried between calls
// is the latched direction per wheel, passed in and returned.
//
// ---- Coordinates ----
// Everything here is in the model's SIGNED WHEEL coordinates, the frame
// cubli_LQR_controller/corner_balance_model.m designed the gain in: wheel i's
// axis is multiplied by frame.wheel_sign[i] (imu/corner_tilt.h) so that "up"
// is (+,+,+) whichever of the 8 corners the cube stands on. The task converts
// at the boundary - it multiplies each measured wheel speed by wheel_sign
// before calling in, and multiplies each returned command by wheel_sign before
// driving the motor. Nothing in this file knows which corner is in use.
//
// State x = [theta1, theta2, theta1_dot, theta2_dot, omega1, omega2, omega3]
//   theta      tilt off the balance point about the model's xp, yp axes [rad]
//   theta_dot  tilt rates about the same axes [rad/s]
//   omega      wheel speeds, signed coordinates [rad/s]
// Output u = -K*x is a commanded wheel SPEED per wheel, because the Nidec
// driver regulates speed; it is mapped to duty through the measured
// effort->speed line. Regulating wheel speed is part of the objective, not
// housekeeping: on a corner it is also what stops the cube spinning on its
// point, since equal speeds on all three wheels make pure yaw (see the YAW
// section of corner_balance_model.m).

// ---------------- Controller gain ----------------
// 3x7 discrete LQR at 200 Hz for the MEASURED plant (a21 = 60.94, k = 0.00429,
// T = 0.572, w_max 316.5), Q = diag([500 500, 10 10, 0.02 0.02 0.02]),
// R = 0.1*I - the edge design's weights, generalised to two tilt axes and
// three wheels. Closed-loop max|z| = 0.9905, the SAME margin the edge build
// ran at for 30 minutes.
//
// PROVENANCE: computed by the numpy cross-check of corner_balance_model.m
// (2026-09-14), which reproduces that script's equations exactly; the .m has
// not yet been run in MATLAB. Re-run it and paste its export block over this
// if anything in the plant changes.
//
// Structure worth knowing, because it is a wiring check rather than a tuning
// artefact: row 3 (wheel 3) has EXACTLY ZERO gain on theta1 and theta1_dot,
// because that wheel's axis is perpendicular to xp and so cannot torque about
// the first tilt axis at all. Rows 1 and 2 are mirror images in those columns.
extern const float CORNER_LQR_K[3][7];

// ---------------- Actuator mapping ----------------
// Effort -> speed line from fit_motor_characterization, inverted. All three
// wheels measured the same to within ~1% on 2026-09-21, so one map serves all
// three; if they ever diverge this becomes per-wheel.
#define CORNER_SPD_MAP_SLOPE        3.3995f   // MEASURED, R^2 0.9994-0.9995
#define CORNER_SPD_MAP_INTERCEPT    -0.572f   // MEASURED

#define CORNER_WHEEL_OMEGA_MAX      314.0f    // rad/s, MEASURED (all three)

// Below this commanded speed, stop the wheel rather than chase a command the
// driver cannot resolve.
#define CORNER_CMD_DEADBAND_RAD_S   8.0f

// Direction hysteresis. Near balance a command dances across zero, and every
// sign flip is a hard reversal the Nidec driver takes as a current spike.
#define CORNER_DIR_HYST_RAD_S       20.0f

// What the controller decided this cycle, per wheel, in SIGNED coordinates.
typedef struct
{
    float omega_cmd[3];     // commanded wheel speed [rad/s], after clamping
    float effort_pct[3];    // magnitude to drive, 0..100
    bool  dir_cw[3];        // direction for the SIGNED command
    bool  stopped[3];       // inside the deadband: hold this wheel still
} corner_command_t;

// Turn one already-decided wheel speed into a clamped command + direction +
// effort. Exposed separately so the task can drive a wheel open-loop if needed.
void corner_map_speed(float omega_cmd, bool prev_dir_cw,
                      float *out_omega, float *out_effort, bool *out_dir_cw,
                      bool *out_stopped);

// Full control law: state in, per-wheel actuator commands out. prev_dir_cw
// carries each wheel's direction hysteresis between calls.
corner_command_t corner_control_step(const float theta[2],
                                     const float theta_dot[2],
                                     const float omega[3],
                                     const bool  prev_dir_cw[3]);
