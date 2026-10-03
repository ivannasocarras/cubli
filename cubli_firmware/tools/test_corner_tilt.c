/*
Host-side test of main/imu/corner_tilt.c, driven through the REAL Madgwick
filter (main/imu/orientation/madgwick.c) on a simulated cube whose true
orientation is known exactly.

Why through the filter and not against hand-made quaternions: the risky part
of corner_tilt is not the vector algebra, it is CONVENTION - which way the
quaternion rotates, which sign the gyro has, which way "up" points in the
sensor frame. A test that builds its own quaternions would share any mistake
it was checking. Here the truth model is plain physics (a right-handed gyro,
an accelerometer reading "up" at rest), and the filter has to agree with it.

Build and run from cubli_firmware/:
    gcc -std=c99 -O2 -Wall -Imain/imu -Imain/imu/orientation \
        tools/test_corner_tilt.c main/imu/corner_tilt.c \
        main/imu/orientation/madgwick.c -lm -o test_corner_tilt
    ./test_corner_tilt
Exits non-zero on any failure.
*/

#include <math.h>
#include <stdio.h>

#include "corner_tilt.h"
#include "orientation/madgwick.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define FS      200.0
#define DT      (1.0 / FS)
#define DEG     (M_PI / 180.0)

static int s_failures = 0;

static void check(int ok, const char *what, double got, double want, double tol)
{
    printf("  [%s] %-52s got %+.5f want %+.5f (tol %.4f)\n",
           ok ? "PASS" : "FAIL", what, got, want, tol);
    if (!ok) s_failures++;
}

static void check_near(const char *what, double got, double want, double tol)
{
    check(fabs(got - want) <= tol, what, got, want, tol);
}

// ---- truth model, in double ----
// C maps WORLD coordinates to SENSOR coordinates: v_s = C v_w. World up is
// +z, so a resting accelerometer reads C * (0,0,1). A right-handed gyro
// reading w (sensor frame) evolves it as dC/dt = -[w]x C.
typedef struct { double m[3][3]; } mat3;

static void mat_mul(const mat3 *a, const mat3 *b, mat3 *out)
{
    mat3 r;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
        {
            r.m[i][j] = 0;
            for (int k = 0; k < 3; k++) r.m[i][j] += a->m[i][k] * b->m[k][j];
        }
    *out = r;
}

// Rotation matrix exp(-[v]x): the sensor-frame view of the world after the
// body turns by rotation vector v.
static mat3 exp_neg_skew(const double v[3])
{
    const double th = sqrt(v[0]*v[0] + v[1]*v[1] + v[2]*v[2]);
    mat3 R = {{{1,0,0},{0,1,0},{0,0,1}}};
    if (th < 1e-15) return R;
    const double k[3] = { -v[0]/th, -v[1]/th, -v[2]/th };
    const double c = cos(th), s = sin(th), t = 1 - c;
    R.m[0][0] = c + k[0]*k[0]*t;      R.m[0][1] = k[0]*k[1]*t - k[2]*s; R.m[0][2] = k[0]*k[2]*t + k[1]*s;
    R.m[1][0] = k[1]*k[0]*t + k[2]*s; R.m[1][1] = c + k[1]*k[1]*t;      R.m[1][2] = k[1]*k[2]*t - k[0]*s;
    R.m[2][0] = k[2]*k[0]*t - k[1]*s; R.m[2][1] = k[2]*k[1]*t + k[0]*s; R.m[2][2] = c + k[2]*k[2]*t;
    return R;
}

static vec3f_t up_of(const mat3 *C)
{
    return (vec3f_t){ (float)C->m[0][2], (float)C->m[1][2], (float)C->m[2][2] };
}

// Start pose: the sensor frame turned so that world up reads as `up_s`.
static mat3 pose_with_up(const double up_s[3])
{
    // Rotate sensor +z onto up_s with the minimal rotation, then express it
    // as C (world->sensor): C * (0,0,1) must equal up_s.
    const double z[3] = { 0, 0, 1 };
    double axis[3] = { z[1]*up_s[2] - z[2]*up_s[1],
                       z[2]*up_s[0] - z[0]*up_s[2],
                       z[0]*up_s[1] - z[1]*up_s[0] };
    const double s = sqrt(axis[0]*axis[0] + axis[1]*axis[1] + axis[2]*axis[2]);
    const double ang = atan2(s, up_s[2]);
    double v[3] = { -axis[0]/s*ang, -axis[1]/s*ang, -axis[2]/s*ang };
    return exp_neg_skew(v);       // exp(+[axis*ang]x): maps z onto up_s
}

// One filter + truth step: turn the body by gyro w for DT, feed the filter.
static void step(mat3 *C, quaternion_t *q, const double w[3])
{
    const double v[3] = { w[0]*DT, w[1]*DT, w[2]*DT };
    mat3 R = exp_neg_skew(v);
    mat_mul(&R, C, C);
    madgwick_update(q, (vec3f_t){ (float)w[0], (float)w[1], (float)w[2] },
                    up_of(C), (float)DT);
}

// Run one corner: acquire, capture the reference, then rock about a known
// axis and compare against truth.
static void run_corner(const char *name, const double up_s_raw[3])
{
    // Expected wheel signs are DERIVED from the configured axes, not written
    // in: the axes are measured hardware facts that change (they did on
    // 2026-09-28), and a hard-coded copy here would just go stale and fail.
    const vec3f_t cfg[3] = { CORNER_WHEEL_AXIS_X_IMU, CORNER_WHEEL_AXIS_Y_IMU,
                             CORNER_WHEEL_AXIS_Z_IMU };
    float expect_sign[3];
    for (int i = 0; i < 3; i++)
    {
        const double d = cfg[i].x * up_s_raw[0] + cfg[i].y * up_s_raw[1] +
                         cfg[i].z * up_s_raw[2];
        expect_sign[i] = (d >= 0) ? +1.0f : -1.0f;
    }
    double n0 = sqrt(up_s_raw[0]*up_s_raw[0] + up_s_raw[1]*up_s_raw[1] + up_s_raw[2]*up_s_raw[2]);
    const double up_s[3] = { up_s_raw[0]/n0, up_s_raw[1]/n0, up_s_raw[2]/n0 };

    printf("\n=== corner %s: up in sensor = (%+.3f %+.3f %+.3f) ===\n",
           name, up_s[0], up_s[1], up_s[2]);

    mat3 C = pose_with_up(up_s);
    quaternion_t q = { 1, 0, 0, 0 };
    const double still[3] = { 0, 0, 0 };

    // Acquire from identity exactly like orientation_task: fast, then flight.
    madgwick_set_beta(MADGWICK_BETA_ACQUIRE);
    for (int i = 0; i < (int)(8.0 * FS); i++) step(&C, &q, still);
    madgwick_set_beta(MADGWICK_BETA);

    // Settle at the flight gain before capturing. Madgwick's step is
    // NORMALIZED, so at the acquisition gain the estimate hops around the
    // true attitude by ~beta*dt = 0.5 * 5 ms = 0.14 deg; capturing the
    // reference at the handover bakes that in as a fixed offset (it did, the
    // first time this test ran: 0.19 deg). At flight beta the hop is ~0.003
    // deg and it closes the gap in well under a second. corner_rock_test.c
    // waits for the same reason.
    for (int i = 0; i < (int)(2.0 * FS); i++) step(&C, &q, still);

    // --- 1. the filter's up matches the truth's up ---
    vec3f_t up_est = corner_tilt_up_from_quat(q);
    vec3f_t up_true = up_of(&C);
    double err = acos(fmin(1.0, up_est.x*up_true.x + up_est.y*up_true.y + up_est.z*up_true.z));
    check_near("up from quaternion vs truth [deg]", err / DEG, 0.0, 0.2);

    // --- 2. frame: plausible, orthonormal, corner signs as expected ---
    corner_tilt_frame_t f;
    int built = corner_tilt_frame_build(up_est, &f);
    check(built, "frame builds on a corner pose", built, 1, 0);
    if (!built) return;

    #define DOT(a,b) ((a).x*(b).x + (a).y*(b).y + (a).z*(b).z)
    check_near("|xp|", sqrt(DOT(f.xp, f.xp)), 1.0, 1e-5);
    check_near("|yp|", sqrt(DOT(f.yp, f.yp)), 1.0, 1e-5);
    check_near("xp . yp", DOT(f.xp, f.yp), 0.0, 1e-5);
    check_near("xp . zp", DOT(f.xp, f.zp), 0.0, 1e-5);
    check_near("yp . zp", DOT(f.yp, f.zp), 0.0, 1e-5);
    for (int i = 0; i < 3; i++)
    {
        char label[64];
        snprintf(label, sizeof label, "wheel_sign[%c]", "XYZ"[i]);
        check_near(label, f.wheel_sign[i], expect_sign[i], 0.0);
    }

    // In SIGNED wheel coordinates the frame must reproduce the model's P
    // exactly (up is on the ideal diagonal in this test).
    const vec3f_t ax[3] = { CORNER_WHEEL_AXIS_X_IMU, CORNER_WHEEL_AXIS_Y_IMU, CORNER_WHEEL_AXIS_Z_IMU };
    const double P[2][3] = { { 1/sqrt(2.0), -1/sqrt(2.0), 0 },
                             { 1/sqrt(6.0),  1/sqrt(6.0), -2/sqrt(6.0) } };
    double worst = 0;
    for (int i = 0; i < 3; i++)
    {
        vec3f_t e = { ax[i].x*f.wheel_sign[i], ax[i].y*f.wheel_sign[i], ax[i].z*f.wheel_sign[i] };
        worst = fmax(worst, fabs(DOT(e, f.xp) - P[0][i]));
        worst = fmax(worst, fabs(DOT(e, f.yp) - P[1][i]));
    }
    check_near("frame reproduces model P (max abs err)", worst, 0.0, 2e-3);

    // --- 3. zero tilt at the reference ---
    corner_tilt_t t0 = corner_tilt_compute(&f, up_est, (vec3f_t){0,0,0});
    check_near("theta1 at reference [deg]", t0.theta[0] / DEG, 0.0, 1e-3);
    check_near("theta2 at reference [deg]", t0.theta[1] / DEG, 0.0, 1e-3);

    // --- 4. rock: body turns about a known tilt-plane axis ---
    // Direction 30 deg from xp toward yp, 4 deg amplitude at 1 Hz. Truth tilt
    // = integral of the body rate along that axis, resolved on xp, yp.
    const double psi = 30 * DEG, amp = 4 * DEG, freq = 1.0;
    const double nx = cos(psi)*f.xp.x + sin(psi)*f.yp.x;
    const double ny = cos(psi)*f.xp.y + sin(psi)*f.yp.y;
    const double nz = cos(psi)*f.xp.z + sin(psi)*f.yp.z;

    double true_ang = 0, max_th_err = 0, max_rate_err = 0;
    for (int i = 0; i < (int)(6.0 * FS); i++)
    {
        const double tt = i * DT;
        const double rate = amp * 2*M_PI*freq * cos(2*M_PI*freq*tt);
        const double w[3] = { rate*nx, rate*ny, rate*nz };
        step(&C, &q, w);
        true_ang += rate * DT;

        corner_tilt_t t = corner_tilt_compute(&f, corner_tilt_up_from_quat(q),
                                              (vec3f_t){ (float)w[0], (float)w[1], (float)w[2] });
        max_th_err   = fmax(max_th_err, fmax(fabs(t.theta[0] - true_ang*cos(psi)),
                                             fabs(t.theta[1] - true_ang*sin(psi))));
        max_rate_err = fmax(max_rate_err, fmax(fabs(t.theta_dot[0] - rate*cos(psi)),
                                               fabs(t.theta_dot[1] - rate*sin(psi))));
    }
    check_near("rock: max |theta - truth| [deg]", max_th_err / DEG, 0.0, 0.3);
    check_near("rock: max |theta_dot - truth| [rad/s]", max_rate_err, 0.0, 1e-4);

    // --- 4b. pure yaw about the balance diagonal moves nothing gravity sees ---
    {
        mat3 C2 = C; quaternion_t q2 = q;
        corner_tilt_t before = corner_tilt_compute(&f, corner_tilt_up_from_quat(q2), (vec3f_t){0,0,0});
        const double w[3] = { f.zp.x * 0.5, f.zp.y * 0.5, f.zp.z * 0.5 };
        double max_leak = 0, max_rate_leak = 0;
        for (int i = 0; i < (int)(2.0 * FS); i++)
        {
            step(&C2, &q2, w);
            corner_tilt_t t = corner_tilt_compute(&f, corner_tilt_up_from_quat(q2),
                                                  (vec3f_t){ (float)w[0], (float)w[1], (float)w[2] });
            max_leak = fmax(max_leak, fmax(fabs(t.theta[0] - before.theta[0]),
                                           fabs(t.theta[1] - before.theta[1])));
            max_rate_leak = fmax(max_rate_leak, fmax(fabs(t.theta_dot[0]), fabs(t.theta_dot[1])));
        }
        check_near("1 rad of pure yaw: tilt change [deg]", max_leak / DEG, 0.0, 0.3);
        check_near("pure yaw: tilt-rate leak [rad/s]", max_rate_leak, 0.0, 1e-5);
    }

    // --- 5. sign: a small POSITIVE body rotation about xp gives +theta1 ---
    {
        mat3 C2 = C; quaternion_t q2 = q;
        corner_tilt_t before = corner_tilt_compute(&f, corner_tilt_up_from_quat(q2), (vec3f_t){0,0,0});
        const double w[3] = { f.xp.x * 0.2, f.xp.y * 0.2, f.xp.z * 0.2 };   // 0.2 rad/s
        for (int i = 0; i < (int)(0.25 * FS); i++) step(&C2, &q2, w);    // +0.05 rad
        corner_tilt_t after = corner_tilt_compute(&f, corner_tilt_up_from_quat(q2), (vec3f_t){0,0,0});
        check_near("+0.05 rad about xp -> d(theta1)", after.theta[0] - before.theta[0], 0.05, 0.003);
        check_near("+0.05 rad about xp -> d(theta2)", after.theta[1] - before.theta[1], 0.0, 0.003);
    }
}

int main(void)
{
    // Three different corners, so the wheel-sign logic is exercised. With the
    // header's axes (X along IMU y, Y along IMU x, Z along IMU z), the sign of
    // each wheel is the sign of that IMU component of up.
    run_corner("(+,+,+)", (double[3]){  1,  1,  1 });
    run_corner("(-,+,+)", (double[3]){ -1,  1,  1 });
    run_corner("(+,-,-)", (double[3]){  1, -1, -1 });

    // Pose gate: face and edge poses must be rejected.
    printf("\n=== pose gate ===\n");
    check(!corner_tilt_is_corner_pose((vec3f_t){ 0, 0, 1 }), "lying on a face is rejected", 0, 0, 0);
    check(!corner_tilt_is_corner_pose((vec3f_t){ 0.7071f, 0, 0.7071f }), "standing on an edge is rejected", 0, 0, 0);
    check(corner_tilt_is_corner_pose((vec3f_t){ 0.62f, 0.55f, 0.56f }), "corner with CoM offset accepted", 1, 1, 0);

    printf("\n%s: %d failure(s)\n", s_failures ? "FAILED" : "ALL PASSED", s_failures);
    return s_failures ? 1 : 0;
}
