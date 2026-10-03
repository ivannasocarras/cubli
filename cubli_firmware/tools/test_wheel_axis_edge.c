/*
Host-side test of main/motor/wheel_axis_edge.c - the decision logic of the
wheel axis test - against a simulated cube, in both stances.

Each trial draws a random true wheel layout (any permutation of IMU axes, any
signs), then plays the procedure: a simulated operator puts the cube down in
some orientation (following the firmware's "turn it" hints), the firmware logic
chooses a wheel to kick, the kick is simulated, and the real wa_analyse /
wa_kick_tipped / wa_plan_record decide what it meant.

FACE stance (the one operators actually use): the cube sits on a turntable and
is free to yaw. Simulated with the turntable's own inertia, bearing drag and
breakaway friction.

EDGE stance: kept because the code supports it, though in practice a cube will
not stand on an edge unaided (see wheel_axis_edge.h). Simulated with the
contact patch and gravity.

Two operator mistakes are injected in both stances:
  HELD  - a hand still on the cube absorbs the kick (no response)
  NUDGE - the cube is already drifting/toppling as the kick fires
What matters is that a trial NEVER finishes with a wrong axis or sign - that
would drive the corner controller's cube over. Running long or giving up is
acceptable; a wrong answer is not.

Build and run from cubli_firmware/:
    gcc -std=c99 -O2 -Wall -Imain/imu -Imain/motor \
        tools/test_wheel_axis_edge.c main/motor/wheel_axis_edge.c -lm \
        -o test_wheel_axis_edge
    ./test_wheel_axis_edge [log-to-write]
*/

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "wheel_axis_edge.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// ---- measured plant ----
#define I2      8.593e-05
#define T_SPD   0.572
#define U_CMD   203.4       // 60% effort, rad/s
#define A21     68.4        // edge gravity term, 1/s^2
#define J_EDGE  0.01457     // body inertia about the edge
#define BAND    0.005       // contact-patch half-width in tilt, rad
#define J_YAW   0.00365     // cube about its own vertical
#define J_PLATE 0.012       // a microwave glass plate: the heavy case
#define C_DRAG  0.005       // turntable viscous drag, N m s/rad
#define TAU_BRK 0.005       // turntable breakaway friction, N m

#define FS      200.0
#define DT      (1.0 / FS)
#define PRE_N   100         // 0.5 s before the step
#define POST_N  100         // 0.5 s after it
#define N       (PRE_N + POST_N)

#define P_HELD  0.15
#define P_NUDGE 0.03
#define MAX_KICKS 60

static double urand(void) { return rand() / (RAND_MAX + 1.0); }
static double nrand(void)
{
    double u = urand() + 1e-12, v = urand();
    return sqrt(-2 * log(u)) * cos(2 * M_PI * v);
}
static double nrand3(void)
{
    double x = nrand();
    return (x > 3) ? 3 : (x < -3) ? -3 : x;
}

// One simulated kick. stance FACE = free yaw on a turntable, EDGE = tipping
// about the supporting edge. coupling is e_w . +IMU[dir]: 0 unless the wheel
// lies along the free axis.
static void simulate(wa_stance_t stance, int dir, int tax, int tsg, int cmd,
                     int held, int nudge, float *t, float (*g)[3])
{
    const double coupling = (tax == dir) ? tsg : 0.0;
    const double J = (stance == WA_STANCE_FACE) ? (J_YAW + J_PLATE) : J_EDGE;
    double th = (stance == WA_STANCE_EDGE) ? (urand() * 2 - 1) * BAND : 0.0;
    double thd = 0, om = 0;
    const int nudge_at = PRE_N - 10;
    const double nudge_sign = (urand() < 0.5) ? -1 : 1;

    for (int i = 0; i < N; i++)
    {
        if (nudge && i == nudge_at)
        {
            if (stance == WA_STANCE_EDGE) th = nudge_sign * (BAND + 0.002);
            else thd = nudge_sign * 0.08;        // someone set it drifting
        }
        for (int s = 0; s < 10; s++)
        {
            const double h = DT / 10;
            const double omd = (i >= PRE_N + 2) ? (cmd * U_CMD - om) / T_SPD : 0.0;
            double tau = held ? 0.0 : -I2 * omd * coupling;

            if (stance == WA_STANCE_EDGE)
            {
                const double eff = (fabs(th) > BAND) ? (th - copysign(BAND, th)) : 0.0;
                tau += A21 * J * sin(eff);
            }
            else
            {
                tau -= C_DRAG * thd;                       // bearing drag
                if (fabs(thd) < 1e-4 && fabs(tau) < TAU_BRK) tau = 0;   // breakaway
                else if (fabs(thd) >= 1e-4) tau -= copysign(TAU_BRK, thd);
            }
            double thdd = tau / J;
            if (held) { thdd = 0; thd = 0; }
            thd += thdd * h;
            th  += thd * h;
            om  += omd * h;
        }
        t[i] = (float)((i - PRE_N) * DT);
        for (int a = 0; a < 3; a++)
            g[i][a] = (float)(((a == dir) ? thd : 0.0) + 0.02 * nrand());
    }
}

// Up-vector for the requested stance and free axis, with realistic slop.
static vec3f_t up_for(wa_stance_t stance, int dir)
{
    float v[3];
    if (stance == WA_STANCE_FACE)
    {
        for (int a = 0; a < 3; a++)
            v[a] = (a == dir) ? (float)((urand() < 0.5 ? -1 : 1) * (1.0 - 0.01 * fabs(nrand3())))
                              : (float)(0.05 * nrand3());
    }
    else
    {
        for (int a = 0; a < 3; a++)
            v[a] = (a == dir) ? (float)(0.05 * nrand3())
                              : (float)((urand() < 0.5 ? -1 : 1) * (0.707 + 0.04 * nrand3()));
    }
    return (vec3f_t){ v[0], v[1], v[2] };
}

static int run_stance(wa_stance_t stance, const char *name, const char *dump_path)
{
    FILE *dump = dump_path ? fopen(dump_path, "w") : NULL;
    const int TRIALS = 3000;
    const float from = (stance == WA_STANCE_FACE) ? WA_RESP_FACE_FROM_S : WA_RESP_EDGE_FROM_S;
    const float to   = (stance == WA_STANCE_FACE) ? WA_RESP_FACE_TO_S   : WA_RESP_EDGE_TO_S;
    int wrong = 0, unfinished = 0, pose_err = 0, kicks_total = 0, kicks_max = 0;
    int held_n = 0, nudge_n = 0;

    for (int trial = 0; trial < TRIALS; trial++)
    {
        srand(1000 + trial);
        int perm[3] = { 0, 1, 2 }, tsg[3];
        for (int i = 2; i > 0; i--) { int j = rand() % (i + 1); int x = perm[i]; perm[i] = perm[j]; perm[j] = x; }
        for (int w = 0; w < 3; w++) tsg[w] = (urand() < 0.5) ? -1 : 1;

        if (dump && trial == 0)
            fprintf(dump, "truth: X=%+d*IMU%c Y=%+d*IMU%c Z=%+d*IMU%c\n",
                    tsg[0], "xyz"[perm[0]], tsg[1], "xyz"[perm[1]], tsg[2], "xyz"[perm[2]]);

        wa_plan_t p;
        wa_plan_init(&p);
        int kicks = 0;

        while (!wa_plan_done(&p) && kicks < MAX_KICKS)
        {
            int dir = -1;
            wa_request_t req;
            const char *why;
            for (int tries = 0; tries < 20; tries++)
            {
                const int d = rand() % 3;
                wa_stance_t seen;
                const vec3f_t up = up_for(stance, d);
                const int got = (stance == WA_STANCE_FACE) ? wa_face_dir(up) : wa_edge_dir(up);
                (void)seen;
                if (got != d) { pose_err++; continue; }
                if (wa_plan_choose(&p, d, &req, &why)) { dir = d; break; }
            }
            if (dir < 0) break;

            const int held = urand() < P_HELD, nudge = urand() < P_NUDGE;
            held_n += held; nudge_n += nudge;

            float t[N], g[N][3], dw[3], along;
            const int w = req.wheel;
            simulate(stance, dir, perm[w], tsg[w], req.cmd, held, nudge, t, g);
            wa_analyse(t, (const float (*)[3])g, N, from, to, dw);
            int e_sign = 0;
            const bool tipped = wa_kick_tipped(dw, dir, req.cmd, &e_sign, &along);
            kicks++;

            if (dump && trial == 0)
            {
                for (int i = 0; i < N; i++)
                {
                    const double om = (t[i] < 0) ? 0
                        : req.cmd * U_CMD * (1 - exp(-t[i] / T_SPD));
                    fprintf(dump, "ECSV,%d,%d,%+d,%d,%d,%.3f,%.4f,%.4f,%.4f,%.1f\n",
                            kicks, w, req.cmd, dir, (int)stance, t[i],
                            g[i][0], g[i][1], g[i][2], om);
                }
                fprintf(dump, "EKICK,%d,%d,%+d,%d,%d,%d\n", kicks, w, req.cmd, dir,
                        (int)stance, tipped);
            }
            wa_plan_record(&p, &req, dir, tipped, e_sign);
        }

        kicks_total += kicks;
        if (kicks > kicks_max) kicks_max = kicks;
        if (!wa_plan_done(&p)) { unfinished++; continue; }
        for (int w = 0; w < 3; w++)
        {
            if (p.axis[w] != perm[w] || p.sign[w] != tsg[w]) { wrong++; break; }
        }
    }
    if (dump) fclose(dump);

    // Signal check: a wheel on the free axis versus one that is not.
    float t[N], g[N][3], dw[3], a1, a2;
    int es;
    srand(1);
    simulate(stance, 1, 1, +1, +1, 0, 0, t, g);
    wa_analyse(t, (const float (*)[3])g, N, from, to, dw);
    const bool tip1 = wa_kick_tipped(dw, 1, +1, &es, &a1);
    simulate(stance, 1, 0, +1, +1, 0, 0, t, g);
    wa_analyse(t, (const float (*)[3])g, N, from, to, dw);
    const bool tip2 = wa_kick_tipped(dw, 1, +1, &es, &a2);

    printf("\n%s stance\n", name);
    printf("  wheel on the free axis : %+.3f rad/s -> %s\n", a1, tip1 ? "moved" : "NO RESPONSE (bad)");
    printf("  wheel not on it        : %+.3f rad/s -> %s\n", a2, tip2 ? "MOVED (bad)" : "no movement");
    printf("  %d trials (%d held kicks, %d nudges injected)\n", TRIALS, held_n, nudge_n);
    printf("  WRONG answers : %d   <- must be 0\n", wrong);
    printf("  unfinished    : %d   (gave up after %d kicks - safe, never wrong)\n", unfinished, MAX_KICKS);
    printf("  kicks per run : mean %.1f, max %d\n", (double)kicks_total / TRIALS, kicks_max);
    printf("  pose misses   : %d\n", pose_err);

    return (wrong == 0 && tip1 && !tip2 && pose_err == 0) ? 0 : 1;
}

int main(int argc, char **argv)
{
    int bad = 0;
    bad |= run_stance(WA_STANCE_FACE, "FACE (turntable)", argc > 1 ? argv[1] : NULL);
    bad |= run_stance(WA_STANCE_EDGE, "EDGE (balanced on an edge)", NULL);
    printf("\n%s\n", bad ? "FAILED" : "ALL PASSED");
    return bad;
}
