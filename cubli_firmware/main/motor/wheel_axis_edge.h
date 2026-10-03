#pragma once

#include <stdbool.h>

#include "imu_types.h"

// ------- Wheel axis identification: the decision logic -------
// Pure functions, no hardware or RTOS, so the part of the wheel-axis test that
// could ASSIGN A WRONG AXIS is host-tested against a simulated cube
// (tools/test_wheel_axis_edge.c). wheel_axis_test.c is the runtime around it.
//
// The idea: put the cube where it is free to rotate about exactly ONE known
// axis, kick one wheel, and see whether the body turns. Only a wheel whose
// spin axis lies along that free axis can move it, so a response identifies
// that wheel's axis, and the direction it turns gives the sign.
//
// TWO STANCES, and why only one of them is practical:
//
//   FACE (use this): the cube sits flat on a turntable - a lazy Susan, a
//     microwave plate on its roller ring, a cake stand. The free axis is
//     vertical, i.e. the face normal, and GRAVITY DOES NOT RESIST TURNING
//     ABOUT IT. The cube just spins a little and stops. Nothing falls.
//
//   EDGE (kept for completeness, normally unusable): stood on an edge, the
//     cube can only tip about that edge. But a kick makes ~0.03 N m while
//     gravity restores with ~0.17 N m at a 10 deg lean, so the wheel can only
//     move the cube within ~2 deg of balance - and on a hard surface the cube
//     only stands unaided within ~0.3 deg of balance. In practice it will not
//     stand at all (confirmed on the bench 2026-09-28), so the operator can
//     never set this stance up. Supported only in case the cube is already
//     being held balanced somehow.
//
// Everything below is stance-agnostic: `dir` is the IMU axis the cube is free
// to rotate about, whichever stance produced it.

// FACE stance: up is along one IMU axis (that axis is vertical).
#define WA_FACE_COS_MIN      0.95f
#define WA_FACE_OFF_MAX      0.25f

// EDGE stance: up is perpendicular to the edge axis and ~45 deg to the others.
#define WA_EDGE_COS_MAX      0.21f
#define WA_EDGE_FACE_MIN     0.50f
#define WA_EDGE_FACE_MAX     0.87f

// A kick "moved it" when the body-rate change about the free axis exceeds this
// and carries most of the response.
#define WA_MIN_KICK_RAD_S    0.05f
#define WA_MIN_ALONG         0.70f

// A found wheel whose confirming kick fails twice is dropped back to unknown:
// the first response was probably something else (a nudge, or a hand on it).
#define WA_CONFIRM_TRIES     2

// Analysis windows, seconds relative to the step. The pre-kick drift is fitted
// as a straight line over WA_FIT_* and subtracted across the response window.
// FACE can use a long window because nothing pulls the cube back, so the
// response keeps growing with wheel speed - roughly 0.5 rad/s by 0.4 s, ten
// times the threshold. EDGE must stop at 160 ms, before gravity takes over.
// Mirrored in tools/fit_wheel_axis.py.
#define WA_FIT_FROM_S        (-0.25f)
#define WA_FIT_TO_S          (0.0f)
#define WA_RESP_FACE_FROM_S  0.06f
#define WA_RESP_FACE_TO_S    0.40f
#define WA_RESP_EDGE_FROM_S  0.06f
#define WA_RESP_EDGE_TO_S    0.16f

typedef enum
{
    WA_STANCE_FACE = 0,     // flat on a turntable: free about the vertical
    WA_STANCE_EDGE = 1,     // balanced on an edge: free about that edge
} wa_stance_t;

typedef enum
{
    WA_UNKNOWN = 0,
    WA_FOUND,               // responded once, awaiting the opposite kick
    WA_CONFIRMED,
} wa_wheel_state_t;

typedef struct
{
    wa_wheel_state_t state[3];
    int  axis[3];           // IMU axis index 0/1/2 (x/y/z), -1 unknown
    int  sign[3];           // +1/-1: the wheel's positive spin direction on it
    int  found_cmd[3];      // command sign of the kick that found it
    int  confirm_misses[3];
    bool tried[3][3];       // tried[wheel][dir]: kicked there, no response
} wa_plan_t;

typedef struct
{
    int wheel;              // 0/1/2 = X/Y/Z
    int cmd;                // +1/-1 speed command sign
} wa_request_t;

// Body-rate change caused by a kick: mean of (gyro - extrapolated pre-kick
// drift) over [resp_from, resp_to], per IMU axis. t[] is relative to the step.
void wa_analyse(const float *t, const float (*g)[3], int n,
                float resp_from, float resp_to, float d_omega[3]);

// The IMU axis the cube is free to rotate about, or -1 if the pose is not one
// this stance recognises. Assumes the IMU axes are parallel to the cube edges.
int wa_face_dir(vec3f_t up);
int wa_edge_dir(vec3f_t up);

// Did a kick with command sign `cmd` about free axis `dir` move the cube? On a
// response, *e_sign is the sign of the wheel's axis along +IMU[dir].
bool wa_kick_tipped(const float d_omega[3], int dir, int cmd, int *e_sign, float *along);

void wa_plan_init(wa_plan_t *p);
bool wa_plan_done(const wa_plan_t *p);
int  wa_plan_confirmed_count(const wa_plan_t *p);

// What to kick with the cube free about `dir`. Returns false (with *why) if
// that orientation is not useful right now - the operator should turn the cube.
// May return true with *why set to an informational note.
bool wa_plan_choose(wa_plan_t *p, int dir, wa_request_t *req, const char **why);

// Folds a kick's outcome into the plan; returns a one-line message for the
// operator.
const char *wa_plan_record(wa_plan_t *p, const wa_request_t *req, int dir,
                           bool tipped, int e_sign);
