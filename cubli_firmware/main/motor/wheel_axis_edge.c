/*
Decision logic for the wheel axis test. See wheel_axis_edge.h.
*/

#include "wheel_axis_edge.h"

#include <math.h>
#include <stddef.h>

void wa_analyse(const float *t, const float (*g)[3], int n,
                float resp_from, float resp_to, float d_omega[3])
{
    for (int a = 0; a < 3; a++)
    {
        float st = 0, sg = 0, stt = 0, stg = 0;
        int   k = 0;
        for (int i = 0; i < n; i++)
        {
            if (t[i] >= WA_FIT_FROM_S && t[i] < WA_FIT_TO_S)
            {
                st += t[i]; sg += g[i][a]; stt += t[i] * t[i]; stg += t[i] * g[i][a];
                k++;
            }
        }
        const float den   = k * stt - st * st;
        const float slope = (fabsf(den) > 1e-9f) ? (k * stg - st * sg) / den : 0.0f;
        const float icpt  = (k > 0) ? (sg - slope * st) / k : 0.0f;

        float sum = 0;
        int   m = 0;
        for (int i = 0; i < n; i++)
        {
            if (t[i] >= resp_from && t[i] <= resp_to)
            {
                sum += g[i][a] - (icpt + slope * t[i]);
                m++;
            }
        }
        d_omega[a] = (m > 0) ? sum / m : 0.0f;
    }
}

// Unit up-vector, or false if it is degenerate.
static bool unit_abs(vec3f_t up, float c[3])
{
    const float n = sqrtf(up.x * up.x + up.y * up.y + up.z * up.z);
    if (n < 1e-6f)
    {
        return false;
    }
    c[0] = fabsf(up.x / n);
    c[1] = fabsf(up.y / n);
    c[2] = fabsf(up.z / n);
    return true;
}

int wa_face_dir(vec3f_t up)
{
    float c[3];
    if (!unit_abs(up, c))
    {
        return -1;
    }
    int d = 0;
    for (int a = 1; a < 3; a++)
    {
        if (c[a] > c[d]) d = a;
    }
    if (c[d] < WA_FACE_COS_MIN)
    {
        return -1;
    }
    for (int a = 0; a < 3; a++)
    {
        if (a != d && c[a] > WA_FACE_OFF_MAX) return -1;
    }
    return d;
}

int wa_edge_dir(vec3f_t up)
{
    float c[3];
    if (!unit_abs(up, c))
    {
        return -1;
    }
    int d = 0;
    for (int a = 1; a < 3; a++)
    {
        if (c[a] < c[d]) d = a;
    }
    if (c[d] > WA_EDGE_COS_MAX)
    {
        return -1;
    }
    for (int a = 0; a < 3; a++)
    {
        if (a != d && (c[a] < WA_EDGE_FACE_MIN || c[a] > WA_EDGE_FACE_MAX)) return -1;
    }
    return d;
}

bool wa_kick_tipped(const float d_omega[3], int dir, int cmd, int *e_sign, float *along)
{
    const float mag = sqrtf(d_omega[0] * d_omega[0] + d_omega[1] * d_omega[1] +
                            d_omega[2] * d_omega[2]);
    const float a = d_omega[dir];
    if (along) *along = a;

    if (fabsf(a) < WA_MIN_KICK_RAD_S || fabsf(a) < WA_MIN_ALONG * mag)
    {
        return false;
    }
    // Speeding a wheel up about +e twists the body about -e. A positive
    // command spins the wheel positive, so the body rate change is opposite
    // the wheel axis: e = -cmd * sign(body rate change).
    *e_sign = (a > 0.0f) ? -cmd : cmd;
    return true;
}

void wa_plan_init(wa_plan_t *p)
{
    for (int w = 0; w < 3; w++)
    {
        p->state[w] = WA_UNKNOWN;
        p->axis[w] = -1;
        p->sign[w] = 0;
        p->found_cmd[w] = 0;
        p->confirm_misses[w] = 0;
        for (int d = 0; d < 3; d++) p->tried[w][d] = false;
    }
}

bool wa_plan_done(const wa_plan_t *p)
{
    return wa_plan_confirmed_count(p) == 3;
}

int wa_plan_confirmed_count(const wa_plan_t *p)
{
    int n = 0;
    for (int w = 0; w < 3; w++)
    {
        if (p->state[w] == WA_CONFIRMED) n++;
    }
    return n;
}

bool wa_plan_choose(wa_plan_t *p, int dir, wa_request_t *req, const char **why)
{
    *why = NULL;

    // A wheel waiting for its confirming kick comes first, in the same
    // orientation, with the opposite command.
    for (int w = 0; w < 3; w++)
    {
        if (p->state[w] == WA_FOUND)
        {
            if (dir != p->axis[w])
            {
                *why = "put it back the way it was for the last kick";
                return false;
            }
            req->wheel = w;
            req->cmd = -p->found_cmd[w];
            return true;
        }
    }

    for (int w = 0; w < 3; w++)
    {
        if (p->state[w] == WA_CONFIRMED && p->axis[w] == dir)
        {
            *why = "this orientation is finished - turn the cube so a different side faces up";
            return false;
        }
    }

    for (int pass = 0; pass < 2; pass++)
    {
        for (int w = 0; w < 3; w++)
        {
            if (p->state[w] == WA_UNKNOWN && !p->tried[w][dir])
            {
                req->wheel = w;
                req->cmd = +1;
                return true;
            }
        }
        // Every unknown wheel was kicked here without a response. Most likely
        // the cube could not turn freely. Start this orientation over.
        for (int w = 0; w < 3; w++)
        {
            if (p->state[w] == WA_UNKNOWN) p->tried[w][dir] = false;
        }
        *why = "no wheel turned the cube in this orientation last round - trying again; "
               "make sure it can spin freely and nothing is touching it";
    }
    *why = "nothing left to test in this orientation";
    return false;
}

const char *wa_plan_record(wa_plan_t *p, const wa_request_t *req, int dir,
                           bool tipped, int e_sign)
{
    const int w = req->wheel;

    if (p->state[w] == WA_FOUND)
    {
        if (tipped)
        {
            if (dir == p->axis[w] && e_sign == p->sign[w])
            {
                p->state[w] = WA_CONFIRMED;
                return "CONFIRMED - it turned the other way this time, exactly as it should";
            }
            p->state[w] = WA_UNKNOWN;
            p->axis[w] = -1;
            p->confirm_misses[w] = 0;
            for (int d = 0; d < 3; d++) p->tried[w][d] = false;
            return "the two kicks DISAGREE - starting this wheel over";
        }
        if (++p->confirm_misses[w] >= WA_CONFIRM_TRIES)
        {
            p->state[w] = WA_UNKNOWN;
            p->tried[w][p->axis[w]] = true;
            p->axis[w] = -1;
            p->confirm_misses[w] = 0;
            return "the second kick never turned it - the first response was probably "
                   "something else; testing this orientation again";
        }
        return "no movement - leave the cube as it is and let it settle; retrying";
    }

    if (tipped)
    {
        p->state[w] = WA_FOUND;
        p->axis[w] = dir;
        p->sign[w] = e_sign;
        p->found_cmd[w] = req->cmd;
        p->confirm_misses[w] = 0;
        return "IT MOVED - found this wheel. Next kick goes the other way to confirm";
    }
    p->tried[w][dir] = true;
    return "no movement - not this wheel; trying the next one";
}
