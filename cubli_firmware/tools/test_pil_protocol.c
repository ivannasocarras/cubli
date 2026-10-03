/*
Host-side test of main/controls/pil_protocol.c - the PIL wire protocol.

It runs a full closed-loop corner recovery THROUGH THE TEXT PROTOCOL, formatting
query lines and parsing reply lines exactly as pil_corner_balance.m will, and
compares the result against calling corner_control_step() directly. That catches
the failure mode a MATLAB session would otherwise find the slow way: a format
string with the wrong field count, a tag that shadows another, a dropped sign.

Build and run from cubli_firmware/:
    gcc -std=c99 -O2 -Wall -Imain/controls \
        tools/test_pil_protocol.c main/controls/pil_protocol.c \
        main/controls/corner_balance_control.c main/controls/balance_control.c \
        -lm -o test_pil_protocol
    ./test_pil_protocol
*/

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "pil_protocol.h"
#include "corner_balance_control.h"
#include "balance_control.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define A21     60.94
#define K_RATIO 0.004291
#define T_SPD   0.572
#define FS      200.0
#define DT      (1.0 / FS)
#define SUB     10
#define DEG     (M_PI / 180.0)
#define LINE    512

static const double P[2][3] = {
    {  0.7071067812, -0.7071067812,  0.0 },
    {  0.4082482905,  0.4082482905, -0.8164965809 },
};

static int failures = 0;

static void check(int ok, const char *what, const char *detail)
{
    printf("  [%s] %-44s %s\n", ok ? "PASS" : "FAIL", what, detail);
    if (!ok) failures++;
}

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

static void integrate(double x[7], const double u[3])
{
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
}

int main(void)
{
    char out[LINE], in[LINE], detail[160];
    pil_state_t st;

    printf("\nhandshake and framing\n");
    pil_state_init(&st);
    check(pil_handle_line("PILPING\n", &st, out, sizeof out) &&
          strcmp(out, "PILREADY") == 0, "PILPING -> PILREADY", out);
    check(!pil_handle_line("I (1234) SOME_TAG: hello\n", &st, out, sizeof out),
          "console noise gets no reply", "");
    check(pil_handle_line("PILQC,bogus\n", &st, out, sizeof out) &&
          strncmp(out, "PILERR", 6) == 0, "malformed corner query -> PILERR", out);

    // The edge tag is a prefix of the corner tag, so ordering matters.
    pil_state_init(&st);
    check(pil_handle_line("PILQ,0.01,0,0\n", &st, out, sizeof out) &&
          strncmp(out, "PILR,", 5) == 0 && strncmp(out, "PILRC", 5) != 0,
          "PILQ routes to the edge law", out);
    pil_state_init(&st);
    check(pil_handle_line("PILQC,0.01,0,0,0,0,0,0\n", &st, out, sizeof out) &&
          strncmp(out, "PILRC,", 6) == 0,
          "PILQC is not shadowed by PILQ", out);

    printf("\ngain echo\n");
    pil_state_init(&st);
    if (pil_handle_line("PILGC\n", &st, out, sizeof out))
    {
        float k[21];
        int n = 0;
        const char *p = out + strlen("PILKC");
        while (n < 21 && *p == ',')
        {
            char *end;
            k[n] = (float)strtod(p + 1, &end);
            if (end == p + 1) break;
            p = end; n++;
        }
        snprintf(detail, sizeof detail, "%d of 21 gains, first %.2f last %.4f",
                 n, n > 0 ? k[0] : 0.0f, n == 21 ? k[20] : 0.0f);
        int match = (n == 21);
        for (int w = 0; w < 3 && match; w++)
            for (int i = 0; i < 7 && match; i++)
                if (fabsf(k[w * 7 + i] - CORNER_LQR_K[w][i]) > 1e-3f) match = 0;
        check(match, "PILKC echoes all 21 gains exactly", detail);
    }
    else
    {
        check(0, "PILGC produced a reply", "");
    }

    printf("\nclosed-loop corner recovery through the protocol\n");
    // ONE trajectory, two ways of asking for each command: over the wire
    // format, and by calling the law directly with the same state. Comparing
    // per-step on identical state isolates the protocol - letting two copies
    // integrate separately would instead measure how the gains amplify the
    // tiny divergence the deadband introduces, which is not what is on test.
    double xw[7] = { 2.0 * DEG, 0, 0, 0, 0, 0, 0 };
    double *xd = xw;
    pil_state_init(&st);
    bool dir_direct[3] = { true, true, true };
    double worst_u = 0, worst_th = 0, worst_u_nondb = 0;
    int db_edge_steps = 0;

    for (int step = 0; step < (int)(3.0 * FS); step++)
    {
        // --- through the protocol, formatted the way MATLAB will ---
        snprintf(in, sizeof in, "PILQC,%.6f,%.6f,%.6f,%.6f,%.4f,%.4f,%.4f\n",
                 xw[0], xw[1], xw[2], xw[3], xw[4], xw[5], xw[6]);
        if (!pil_handle_line(in, &st, out, sizeof out) ||
            strncmp(out, "PILRC,", 6) != 0)
        {
            check(0, "protocol replied to every query", in);
            break;
        }
        double uw[3], ew[3];
        int dw[3], sw[3];
        if (sscanf(out + 6, "%lf,%lf,%lf,%lf,%lf,%lf,%d,%d,%d,%d,%d,%d",
                   &uw[0], &uw[1], &uw[2], &ew[0], &ew[1], &ew[2],
                   &dw[0], &dw[1], &dw[2], &sw[0], &sw[1], &sw[2]) != 12)
        {
            check(0, "reply has all 12 fields", out);
            break;
        }
        for (int w = 0; w < 3; w++) if (sw[w]) uw[w] = 0.0;

        // --- the same step, calling the law directly ---
        const float th[2]  = { (float)xd[0], (float)xd[1] };
        const float rt[2]  = { (float)xd[2], (float)xd[3] };
        const float om[3]  = { (float)xd[4], (float)xd[5], (float)xd[6] };
        const corner_command_t c = corner_control_step(th, rt, om, dir_direct);
        double ud[3];
        for (int w = 0; w < 3; w++)
        {
            dir_direct[w] = c.dir_cw[w];
            ud[w] = c.stopped[w] ? 0.0 : c.omega_cmd[w];
            const double d = fabs(uw[w] - ud[w]);
            if (d > worst_u) worst_u = d;
            // A disagreement bigger than formatting noise can only come from
            // one path landing on the far side of the deadband: the state goes
            // over the wire as text, so it is rounded, and right at the
            // threshold one side stops the wheel while the other commands the
            // deadband value. Anything else would be a protocol bug.
            if (d > 0.01)
            {
                const double lo = fmin(fabs(uw[w]), fabs(ud[w]));
                const double hi = fmax(fabs(uw[w]), fabs(ud[w]));
                if (lo == 0.0 && hi < CORNER_CMD_DEADBAND_RAD_S + 0.5) db_edge_steps++;
                else if (d > worst_u_nondb) worst_u_nondb = d;
            }
        }

        // The step advances on the WIRE command: that is the loop the cube
        // would actually fly. Record how far the direct command would have
        // moved the same state differently, as a trajectory-level figure.
        double xalt[7];
        memcpy(xalt, xw, sizeof xalt);
        integrate(xw, uw);
        integrate(xalt, ud);
        const double dth = fabs(sqrt(xw[0] * xw[0] + xw[1] * xw[1]) -
                                sqrt(xalt[0] * xalt[0] + xalt[1] * xalt[1]));
        if (dth > worst_th) worst_th = dth;
    }

    // How much disagreement the wire format alone can cause: the state is sent
    // at 1e-6 rad / 1e-4 rad/s, so each rounded field moves the command by at
    // most half a unit times its gain. Anything under that is the text format,
    // not a bug - and with gains of ~14000 it is not negligible.
    double bound = 0;
    for (int i = 0; i < 4; i++) bound += 0.5e-6 * fabs(CORNER_LQR_K[0][i]);
    for (int i = 4; i < 7; i++) bound += 0.5e-4 * fabs(CORNER_LQR_K[0][i]);
    snprintf(detail, sizeof detail, "%.4f rad/s vs a %.4f rounding bound",
             worst_u_nondb, bound);
    check(worst_u_nondb <= bound, "commands agree to the wire's precision", detail);
    snprintf(detail, sizeof detail,
             "%d step(s), up to %.2f rad/s - the deadband is %.1f",
             db_edge_steps, worst_u, CORNER_CMD_DEADBAND_RAD_S);
    check(worst_u < CORNER_CMD_DEADBAND_RAD_S + 0.5,
          "deadband-edge disagreements bounded by the deadband", detail);
    snprintf(detail, sizeof detail, "max per-step tilt diff %.2e deg", worst_th / DEG);
    check(worst_th / DEG < 1e-3, "one step of either command lands together", detail);
    snprintf(detail, sizeof detail, "settled to %.4f deg",
             sqrt(xw[0] * xw[0] + xw[1] * xw[1]) / DEG);
    check(sqrt(xw[0] * xw[0] + xw[1] * xw[1]) / DEG < 0.1,
          "recovers from 2 deg over the protocol", detail);

    printf("\n%s: %d failure(s)\n", failures ? "FAILED" : "ALL PASSED", failures);
    return failures ? 1 : 0;
}
