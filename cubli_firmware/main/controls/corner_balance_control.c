/*
The corner (vertex) balancing control law, with no hardware or RTOS
dependencies, so the same code runs under the real 200 Hz task and under a PIL
harness. See corner_balance_control.h for the coordinate conventions.
*/

#include "corner_balance_control.h"

#include <math.h>

// Rows = wheels 1..3, columns = [theta1, theta2, theta1_dot, theta2_dot,
//                                omega1, omega2, omega3].
// See the header for provenance and for why row 3 has zeros in columns 1 and 3.
const float CORNER_LQR_K[3][7] = {
    { -14026.77f,  -8098.36f, -1796.85f, -1037.41f, -1.3371f,  0.7160f,  0.7160f },
    {  14026.77f,  -8098.36f,  1796.85f, -1037.41f,  0.7160f, -1.3371f,  0.7160f },
    {      0.00f,  16196.72f,     0.00f,  2074.82f,  0.7160f,  0.7160f, -1.3371f },
};

void corner_map_speed(float omega_cmd, bool prev_dir_cw,
                      float *out_omega, float *out_effort, bool *out_dir_cw,
                      bool *out_stopped)
{
    if (omega_cmd >  CORNER_WHEEL_OMEGA_MAX) omega_cmd =  CORNER_WHEEL_OMEGA_MAX;
    if (omega_cmd < -CORNER_WHEEL_OMEGA_MAX) omega_cmd = -CORNER_WHEEL_OMEGA_MAX;
    *out_omega = omega_cmd;

    if (fabsf(omega_cmd) < CORNER_CMD_DEADBAND_RAD_S)
    {
        *out_effort  = 0.0f;
        *out_dir_cw  = prev_dir_cw;
        *out_stopped = true;
        return;
    }
    *out_stopped = false;

    if (omega_cmd > CORNER_DIR_HYST_RAD_S)
    {
        *out_dir_cw = true;
    }
    else if (omega_cmd < -CORNER_DIR_HYST_RAD_S)
    {
        *out_dir_cw = false;
    }
    else
    {
        // Between the thresholds: keep the direction we already had.
        *out_dir_cw = prev_dir_cw;
    }

    float effort = (fabsf(omega_cmd) - CORNER_SPD_MAP_INTERCEPT) / CORNER_SPD_MAP_SLOPE;
    if (effort < 0.0f)   effort = 0.0f;
    if (effort > 100.0f) effort = 100.0f;
    *out_effort = effort;
}

corner_command_t corner_control_step(const float theta[2],
                                     const float theta_dot[2],
                                     const float omega[3],
                                     const bool  prev_dir_cw[3])
{
    const float x[7] = {
        theta[0], theta[1], theta_dot[0], theta_dot[1],
        omega[0], omega[1], omega[2],
    };

    corner_command_t out;
    for (int w = 0; w < 3; w++)
    {
        float u = 0.0f;
        for (int i = 0; i < 7; i++)
        {
            u -= CORNER_LQR_K[w][i] * x[i];
        }
        corner_map_speed(u, prev_dir_cw[w], &out.omega_cmd[w], &out.effort_pct[w],
                         &out.dir_cw[w], &out.stopped[w]);
    }
    return out;
}
