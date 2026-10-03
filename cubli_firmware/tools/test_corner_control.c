/*
Host-side closed-loop test of main/controls/corner_balance_control.c against
the nonlinear corner plant from cubli_LQR_controller/corner_balance_model.m.

This is PIL without the cube: the REAL control law drives a simulated vertex,
so the gain matrix as transcribed into C, the sign conventions, the clamp, the
deadband and the speed mapping are all exercised together. A sign error here is
the difference between catching the cube and driving it over, and this is the
cheapest place to find one.

Plant (signed wheel coordinates, exactly as the .m):
    theta'' = a21 * sinc(|theta|) * theta - (k/T) * P * (u - w)
    w'      = (u - w) / T
with the deadband modelled honestly: a wheel the law reports as "stopped" is
commanded to zero speed, not to omega_cmd.

Build and run from cubli_firmware/:
    gcc -std=c99 -O2 -Wall -Imain/controls \
        tools/test_corner_control.c main/controls/corner_balance_control.c \
        -lm -o test_corner_control
    ./test_corner_control
*/

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "corner_balance_control.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// ---- measured plant, as corner_balance_model.m derives it ----
#define A21     60.94
#define K_RATIO 0.004291        // I2 / J about the vertex
#define T_SPD   0.572
#define FS      200.0
#define DT      (1.0 / FS)
#define SUB     10
#define DEG     (M_PI / 180.0)

static const double P[2][3] = {
    {  0.7071067812, -0.7071067812,  0.0 },
    {  0.4082482905,  0.4082482905, -0.8164965809 },
};

static int failures = 0;

static void check(int ok, const char *what, const char *detail)
{
    printf("  [%s] %-46s %s\n", ok ? "PASS" : "FAIL", what, detail);
    if (!ok) failures++;
}

// x = [th1, th2, thd1, thd2, w1, w2, w3]
static void deriv(const double x[7], const double u[3], double dx[7])
{
    const double phi = sqrt(x[0] * x[0] + x[1] * x[1]);
    const double sc = (phi < 1e-6) ? (1 - phi * phi / 6) : (sin(phi) / phi);
    dx[0] = x[2];
    dx[1] = x[3];
    for (int a = 0; a < 2; a++)
    {
        double coup = 0;
        for (int w = 0; w < 3; w++) coup += P[a][w] * (u[w] - x[4 + w]);
        dx[2 + a] = A21 * sc * x[a] - (K_RATIO / T_SPD) * coup;
    }
    for (int w = 0; w < 3; w++) dx[4 + w] = (u[w] - x[4 + w]) / T_SPD;
}

// One closed-loop run from an initial tilt of `deg` in direction `psi`.
// Returns 1 if it settles upright, 0 if it tips past 45 deg or fails to settle.
static int run(double deg, double psi, double *peak_w, double *peak_cmd,
               double *final_deg, double *final_w)
{
    double x[7] = { deg * DEG * cos(psi), deg * DEG * sin(psi), 0, 0, 0, 0, 0 };
    bool dir[3] = { true, true, true };
    *peak_w = 0; *peak_cmd = 0;

    for (int step = 0; step < (int)(4.0 * FS); step++)
    {
        const float theta[2]  = { (float)x[0], (float)x[1] };
        const float thetad[2] = { (float)x[2], (float)x[3] };
        const float omega[3]  = { (float)x[4], (float)x[5], (float)x[6] };

        const corner_command_t c = corner_control_step(theta, thetad, omega, dir);
        double u[3];
        for (int w = 0; w < 3; w++)
        {
            dir[w] = c.dir_cw[w];
            u[w] = c.stopped[w] ? 0.0 : c.omega_cmd[w];
            if (fabs(c.omega_cmd[w]) > *peak_cmd) *peak_cmd = fabs(c.omega_cmd[w]);
            if (fabs(x[4 + w]) > *peak_w) *peak_w = fabs(x[4 + w]);
        }

        for (int s = 0; s < SUB; s++)
        {
            const double h = DT / SUB;
            double k1[7], k2[7], k3[7], k4[7], tmp[7];
            deriv(x, u, k1);
            for (int i = 0; i < 7; i++) tmp[i] = x[i] + h / 2 * k1[i];
            deriv(tmp, u, k2);
            for (int i = 0; i < 7; i++) tmp[i] = x[i] + h / 2 * k2[i];
            deriv(tmp, u, k3);
            for (int i = 0; i < 7; i++) tmp[i] = x[i] + h * k3[i];
            deriv(tmp, u, k4);
            for (int i = 0; i < 7; i++)
                x[i] += h / 6 * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]);
        }

        if (sqrt(x[0] * x[0] + x[1] * x[1]) > M_PI / 4)
        {
            *final_deg = sqrt(x[0] * x[0] + x[1] * x[1]) / DEG;
            if (final_w) *final_w = 0;
            return 0;
        }
    }
    if (final_w)
        *final_w = fmax(fmax(fabs(x[4]), fabs(x[5])), fabs(x[6]));
    *final_deg = sqrt(x[0] * x[0] + x[1] * x[1]) / DEG;
    return *final_deg < 1.0;
}

int main(void)
{
    char buf[128];

    // --- 1. the gain's structural zeros: a wiring check, not a tuning choice.
    // Wheel 3's axis is perpendicular to xp, so it cannot torque about tilt
    // axis 1 at all; rows 1 and 2 must mirror each other in those columns.
    printf("\ngain matrix structure\n");
    check(CORNER_LQR_K[2][0] == 0.0f && CORNER_LQR_K[2][2] == 0.0f,
          "wheel 3 has zero gain on theta1, theta1_dot", "");
    check(fabsf(CORNER_LQR_K[0][0] + CORNER_LQR_K[1][0]) < 1e-3f &&
          fabsf(CORNER_LQR_K[0][2] + CORNER_LQR_K[1][2]) < 1e-3f,
          "wheels 1 and 2 mirror in the theta1 columns", "");
    check(CORNER_LQR_K[0][0] < 0 && CORNER_LQR_K[0][1] < 0,
          "tilt gains negative (u opposes the lean)", "");

    // --- 2. the actuator mapping round-trips through the measured line.
    printf("\nactuator mapping\n");
    {
        float om, eff; bool d, st;
        corner_map_speed(170.0f, true, &om, &eff, &d, &st);
        const float expect = (170.0f - CORNER_SPD_MAP_INTERCEPT) / CORNER_SPD_MAP_SLOPE;
        snprintf(buf, sizeof buf, "%.1f%% (expected %.1f%%)", eff, expect);
        check(fabsf(eff - expect) < 0.01f && d && !st, "170 rad/s -> effort", buf);

        corner_map_speed(-500.0f, true, &om, &eff, &d, &st);
        snprintf(buf, sizeof buf, "%.1f rad/s", om);
        check(fabsf(om + CORNER_WHEEL_OMEGA_MAX) < 1e-3f && !d,
              "-500 rad/s clamps to -w_max, dir flips", buf);

        corner_map_speed(3.0f, true, &om, &eff, &d, &st);
        check(st && eff == 0.0f, "3 rad/s is inside the deadband -> stopped", "");

        corner_map_speed(10.0f, false, &om, &eff, &d, &st);
        check(!st && d == false, "10 rad/s keeps the latched direction (hysteresis)", "");
    }

    // --- 3. one wheel pushed, the other two must respond too: on a corner no
    // single wheel can correct a tilt alone, so a lean must command all three.
    printf("\ncontrol law\n");
    {
        const float th[2] = { 0.01f, 0.0f }, td[2] = { 0, 0 }, w[3] = { 0, 0, 0 };
        const bool d[3] = { true, true, true };
        const corner_command_t c = corner_control_step(th, td, w, d);
        snprintf(buf, sizeof buf, "u = %.0f, %.0f, %.0f rad/s",
                 c.omega_cmd[0], c.omega_cmd[1], c.omega_cmd[2]);
        check(c.omega_cmd[0] > 0 && c.omega_cmd[1] < 0 &&
              fabsf(c.omega_cmd[2]) < 1e-3f,
              "tilt about xp drives wheels 1,2 oppositely, 3 not at all", buf);
    }
    {
        // The gain on wheel speed is POSITIVE by design: u1 = +1.34*w1, so the
        // command runs AHEAD of a spinning wheel rather than braking it. That
        // is not a transcription slip - the proven edge gain does the same
        // (+2.05*w), which makes the wheel subsystem unstable on its own at
        // (|K_w| - 1)/T and leaves it to be regulated THROUGH the tilt
        // coupling. Wheel speed coming back to zero is therefore a closed-loop
        // property, checked in the recovery runs below, not a per-sample one.
        const float th[2] = { 0, 0 }, td[2] = { 0, 0 }, w[3] = { 100.0f, 0, 0 };
        const bool d[3] = { true, true, true };
        const corner_command_t c = corner_control_step(th, td, w, d);
        snprintf(buf, sizeof buf, "u1 = %+.1f rad/s at w1 = +100 (ahead, as designed)",
                 c.omega_cmd[0]);
        check(c.omega_cmd[0] > 100.0f, "wheel-speed gain is positive, like the edge gain", buf);
    }

    // --- 4. closed loop on the nonlinear plant, swept over tilt direction.
    printf("\nclosed-loop recovery (nonlinear plant, real C law)\n");
    double worst_env = 99, best_env = 0;
    for (int i = 0; i < 6; i++)
    {
        const double psi = i * (M_PI / 3) / 5;   // 0..60 deg covers the symmetry
        double env = 0, pw, pc, fd;
        for (double deg = 0.25; deg <= 6.0; deg += 0.25)
        {
            if (run(deg, psi, &pw, &pc, &fd, NULL)) env = deg;
            else break;
        }
        if (env < worst_env) worst_env = env;
        if (env > best_env) best_env = env;
    }
    snprintf(buf, sizeof buf, "worst %.2f deg, best %.2f deg (model said 2.50-2.75)",
             worst_env, best_env);
    check(worst_env >= 2.0, "recovery envelope matches the model", buf);

    {
        double pw, pc, fd, fw;
        const int ok = run(2.0, 0.0, &pw, &pc, &fd, &fw);
        snprintf(buf, sizeof buf, "settles to %.3f deg, peak wheel %.0f rad/s, peak cmd %.0f",
                 fd, pw, pc);
        check(ok, "recovers from 2 deg and settles upright", buf);
        check(pw < CORNER_WHEEL_OMEGA_MAX, "peak wheel speed stays inside w_max", "");
        snprintf(buf, sizeof buf, "max |w| = %.1f rad/s after 4 s", fw);
        check(fw < 10.0, "wheels unwind back toward zero in closed loop", buf);
    }

    printf("\n%s: %d failure(s)\n", failures ? "FAILED" : "ALL PASSED", failures);
    return failures ? 1 : 0;
}
