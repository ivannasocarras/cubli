#pragma once

#include "esp_err.h"

// ------- Corner (vertex) balancing controller -------
// Closes the 3-wheel, 2-axis LQR designed in
// cubli_LQR_controller/corner_balance_model.m around all three reaction
// wheels, at 200 Hz. The single-axis edge controller (balance_task.h) is the
// proven predecessor - it balanced this cube for ~30 minutes on 2026-09-05 -
// and every safety and signal-conditioning decision here is inherited from it.
//
// Run this INSTEAD OF balance_task_start() / reaction_wheel_task_start(): they
// own the same motors. orientation_task_start() must already be running.
//
// PREREQUISITES:
//   * the wheel axes in imu/corner_tilt.h, measured with
//     CUBLI_MODE_WHEEL_AXIS. A wrong axis or sign drives the cube over.
//   * the tilt sensing validated by tools/fit_corner_rock.py.
//
// The balance reference is NOT a prerequisite: any of the 8 corners works, and
// if the cube is held still on a corner the task has no reference for, it
// measures one there and saves it. A reference from CUBLI_MODE_CORNER_ROCK is
// reused when the cube is on that same corner.
//
// SAFETY: identical model to the edge task. Motors boot disarmed; the loop
// arms at exactly one point (the moment it engages, after the cube has been
// held near its balance point) and disarms on every exit - operator stop,
// fault, tilt cutoff. A fault is STICKY until the board is reset, because a
// controller that re-arms itself while the cube is being handled is how people
// get hurt.
esp_err_t corner_balance_task_start(void);

typedef enum
{
    CORNER_STATE_CAPTURE,   // measuring the balance point on the corner in use
    CORNER_STATE_IDLE,      // braked and disarmed, waiting to be placed
    CORNER_STATE_ACTIVE,    // closed loop running
    CORNER_STATE_FAULT,     // tripped; wheels braked until reset
} corner_state_t;

typedef enum
{
    CORNER_FAULT_NONE,
    CORNER_FAULT_TILT,          // tipped past the cutoff
    CORNER_FAULT_WHEEL_SPEED,   // a wheel ran away / momentum saturated
    CORNER_FAULT_YAW,           // spinning up about the vertical on its point
    CORNER_FAULT_IMU_STALE,     // orientation task stopped publishing
    CORNER_FAULT_BATTERY,       // pack below the cutoff
} corner_fault_t;

// Published every control cycle for the telemetry transports. theta is
// measured from the stored corner balance point, on the model's tilt axes.
typedef struct
{
    corner_state_t state;
    corner_fault_t fault;
    float theta_rad[2];         // tilt error about xp, yp
    float theta_dot_rad_s[2];   // tilt rates about xp, yp
    float tilt_rad;             // total tilt magnitude
    float wheel_omega_rad_s[3]; // measured wheel speeds, signed coordinates
    float omega_cmd_rad_s[3];   // controller output before mapping
    float effort_pct[3];        // what was actually commanded, 0..100
} corner_telemetry_t;

// Thread-safe copy of the most recent control cycle. All zeros until
// corner_balance_task_start() has run.
void corner_balance_task_get_telemetry(corner_telemetry_t *out);
