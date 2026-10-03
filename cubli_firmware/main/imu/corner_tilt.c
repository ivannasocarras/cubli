/*
Two-axis tilt for vertex balancing: quaternion + gyro -> [theta, theta_dot]
on the corner model's tilt axes. See corner_tilt.h for the maths and the
frame conventions.
*/

#include "corner_tilt.h"

#include <math.h>

// A corner pose puts every wheel axis at |cos| = 1/sqrt(3) = 0.577 from up.
// A face pose gives (1, 0, 0), an edge pose (0.707, 0.707, 0).
//
// Widened from 0.40-0.75 to 0.32-0.80 on 2026-09-28: holding a cube on a corner
// by hand, the first attempts were landing well outside the tighter band, so
// capture never started and the operator got no explanation. This accepts a
// hand-hold up to roughly 15 deg off, and still rejects an edge (that zero
// third component is nowhere near 0.32) and a face by a wide margin.
//
// Being generous here costs nothing in safety - it only decides whether a
// balance point may be MEASURED, and the measurement is whatever the operator
// is holding. A pose 15 deg off true balance simply saturates the wheels and
// trips, which is informative rather than dangerous.
#define CORNER_POSE_COS_MIN   0.32f
#define CORNER_POSE_COS_MAX   0.80f

static const vec3f_t s_wheel_axis[3] = {
    CORNER_WHEEL_AXIS_X_IMU,
    CORNER_WHEEL_AXIS_Y_IMU,
    CORNER_WHEEL_AXIS_Z_IMU,
};

static float dot(vec3f_t a, vec3f_t b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

static vec3f_t cross(vec3f_t a, vec3f_t b)
{
    return (vec3f_t){ a.y * b.z - a.z * b.y,
                      a.z * b.x - a.x * b.z,
                      a.x * b.y - a.y * b.x };
}

static vec3f_t scale(vec3f_t a, float s)
{
    return (vec3f_t){ a.x * s, a.y * s, a.z * s };
}

static vec3f_t sub(vec3f_t a, vec3f_t b)
{
    return (vec3f_t){ a.x - b.x, a.y - b.y, a.z - b.z };
}

static vec3f_t add(vec3f_t a, vec3f_t b)
{
    return (vec3f_t){ a.x + b.x, a.y + b.y, a.z + b.z };
}

static bool normalize(vec3f_t *a)
{
    const float n = sqrtf(dot(*a, *a));
    if (n < 1e-6f)
    {
        return false;
    }
    *a = scale(*a, 1.0f / n);
    return true;
}

vec3f_t corner_tilt_up_from_quat(quaternion_t q)
{
    // Madgwick's predicted gravity direction (the objective function in
    // madgwick_update's correction step): what a resting accelerometer reads,
    // i.e. world UP expressed in the sensor frame.
    return (vec3f_t){
        2.0f * (q.x * q.z - q.w * q.y),
        2.0f * (q.w * q.x + q.y * q.z),
        q.w * q.w - q.x * q.x - q.y * q.y + q.z * q.z,
    };
}

bool corner_tilt_is_corner_pose(vec3f_t up)
{
    if (!normalize(&up))
    {
        return false;
    }
    for (int i = 0; i < 3; i++)
    {
        const float c = fabsf(dot(s_wheel_axis[i], up));
        if (c < CORNER_POSE_COS_MIN || c > CORNER_POSE_COS_MAX)
        {
            return false;
        }
    }
    return true;
}

void corner_tilt_pose_cosines(vec3f_t up, float out[3])
{
    if (!normalize(&up))
    {
        out[0] = out[1] = out[2] = 0.0f;
        return;
    }
    for (int i = 0; i < 3; i++)
    {
        out[i] = fabsf(dot(s_wheel_axis[i], up));
    }
}

const char *corner_tilt_pose_name(vec3f_t up)
{
    float c[3];
    corner_tilt_pose_cosines(up, c);

    int near_zero = 0, near_one = 0, near_diag = 0;
    for (int i = 0; i < 3; i++)
    {
        if (c[i] < 0.20f) near_zero++;
        if (c[i] > 0.90f) near_one++;
        if (c[i] > 0.45f && c[i] < 0.70f) near_diag++;
    }
    if (near_one == 1 && near_zero == 2) return "FACE";
    if (near_zero == 1 && c[0] + c[1] + c[2] > 1.2f) return "EDGE";
    if (near_diag == 3) return "CORNER";
    return "between";
}

bool corner_tilt_frame_build(vec3f_t up_ref, corner_tilt_frame_t *frame)
{
    if (!normalize(&up_ref) || !corner_tilt_is_corner_pose(up_ref))
    {
        return false;
    }

    // Signed wheel axes: flip any wheel pointing downhill so that, in these
    // coordinates, up is (+,+,+) - the corner the model was designed on.
    vec3f_t e[3];
    for (int i = 0; i < 3; i++)
    {
        frame->wheel_sign[i] = (dot(s_wheel_axis[i], up_ref) >= 0.0f) ? 1.0f : -1.0f;
        e[i] = scale(s_wheel_axis[i], frame->wheel_sign[i]);
    }

    // The model's ideal tilt axes, then projected into the plane truly
    // perpendicular to the MEASURED up (Gram-Schmidt), so tilt is zero where
    // the cube actually balances rather than on the geometric diagonal.
    const vec3f_t zp = up_ref;
    vec3f_t xp = sub(e[0], e[1]);                               // (1,-1, 0)
    vec3f_t yp = sub(add(e[0], e[1]), scale(e[2], 2.0f));       // (1, 1,-2)

    xp = sub(xp, scale(zp, dot(xp, zp)));
    if (!normalize(&xp))
    {
        return false;
    }
    yp = sub(yp, scale(zp, dot(yp, zp)));
    yp = sub(yp, scale(xp, dot(yp, xp)));
    if (!normalize(&yp))
    {
        return false;
    }

    frame->zp = zp;
    frame->xp = xp;
    frame->yp = yp;
    return true;
}

corner_tilt_t corner_tilt_compute(const corner_tilt_frame_t *frame,
                                  vec3f_t up, vec3f_t gyro_rads)
{
    corner_tilt_t out = { 0 };

    if (!normalize(&up))
    {
        return out;
    }

    // u x u_ref points along the axis the body has rotated about relative to
    // balance, with length sin(tilt). atan2 against the cosine makes the
    // magnitude exact at any angle, not just small ones.
    const vec3f_t c   = cross(up, frame->zp);
    const float   s   = sqrtf(dot(c, c));
    const float   ang = atan2f(s, dot(up, frame->zp));

    vec3f_t phi = { 0 };
    if (s > 1e-9f)
    {
        phi = scale(c, ang / s);
    }

    out.theta[0] = dot(phi, frame->xp);
    out.theta[1] = dot(phi, frame->yp);
    out.tilt_rad = ang;

    // Near balance the tilt rate is the body rate's component in the tilt
    // plane; the yaw component (along zp) moves nothing gravity acts on.
    out.theta_dot[0] = dot(gyro_rads, frame->xp);
    out.theta_dot[1] = dot(gyro_rads, frame->yp);
    return out;
}
