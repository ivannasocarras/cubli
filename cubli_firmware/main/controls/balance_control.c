/*
The balancing control law, with no hardware or RTOS dependencies, so the same
code runs under the real 200 Hz task and under the PIL harness.
*/

#include "balance_control.h"

#include <math.h>

// PLACEHOLDERS - regenerate with edge_balance_model.m once the cube has been
// measured and the motors characterized.
// Discrete LQR at 200 Hz for the MEASURED plant (2026-08-23):
//   a21 = 68.4 (release-and-fall fit), k = I2/J = 0.0059, T = 0.572 s
// Q = diag([500, 10, 0.02]), R = 0.1 - same weights as the previous gain, so
// the 3x increase is the plant being weaker, not a retune.
//
// The previous gain { -5214.8, -698.8, -2.054 } was designed against the
// placeholder plant (a21 ~ 49.6, T = 0.30, w_max = 800) and is too soft here.
const float LQR_K[3] = { -15996.605f, -1934.199f, -2.05063f };

balance_command_t balance_map_speed(float omega_cmd, bool prev_dir_cw)
{
    balance_command_t out = {
        .omega_cmd  = 0.0f,
        .effort_pct = 0.0f,
        .dir_cw     = prev_dir_cw,
        .stopped    = false,
    };

    // Clamp to what the driver can actually be asked for. Biased, the command
    // stays on one side of zero so the wheel never reverses and never falls
    // into the deadzone; unbiased it may swing symmetrically through zero.
#if BALANCE_USE_WHEEL_BIAS
    if (omega_cmd < BALANCE_WHEEL_MIN_RAD_S) omega_cmd = BALANCE_WHEEL_MIN_RAD_S;
    if (omega_cmd > BALANCE_WHEEL_OMEGA_MAX) omega_cmd = BALANCE_WHEEL_OMEGA_MAX;
#else
    if (omega_cmd >  BALANCE_WHEEL_OMEGA_MAX) omega_cmd =  BALANCE_WHEEL_OMEGA_MAX;
    if (omega_cmd < -BALANCE_WHEEL_OMEGA_MAX) omega_cmd = -BALANCE_WHEEL_OMEGA_MAX;
#endif
    out.omega_cmd = omega_cmd;

#if !BALANCE_USE_WHEEL_BIAS
    // Only meaningful unbiased: while biased the command is held above
    // BALANCE_WHEEL_MIN_RAD_S and stopping the wheel is never wanted.
    if (fabsf(omega_cmd) < BALANCE_CMD_DEADBAND_RAD_S)
    {
        out.stopped = true;
        return out;
    }
#endif

    if (omega_cmd > BALANCE_DIR_HYST_RAD_S)
    {
        out.dir_cw = true;
    }
    else if (omega_cmd < -BALANCE_DIR_HYST_RAD_S)
    {
        out.dir_cw = false;
    }
    // between the thresholds: keep the direction we already had

    float effort = (fabsf(omega_cmd) - BALANCE_SPD_MAP_INTERCEPT) / BALANCE_SPD_MAP_SLOPE;
    if (effort < 0.0f)   effort = 0.0f;
    if (effort > 100.0f) effort = 100.0f;
    out.effort_pct = effort;

    return out;
}

balance_command_t balance_control_step(float theta,
                                       float theta_dot,
                                       float omega,
                                       bool  prev_dir_cw)
{
    // The gain runs on the wheel speed measured RELATIVE to the bias.
    // Unbiased (BALANCE_BIAS == 0) this reduces exactly to u = -K*x.
    const float omega_rel = omega - BALANCE_BIAS;

    const float omega_cmd = BALANCE_BIAS
                          - (LQR_K[0] * theta +
                             LQR_K[1] * theta_dot +
                             LQR_K[2] * omega_rel);

    return balance_map_speed(omega_cmd, prev_dir_cw);
}
