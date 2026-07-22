#pragma once

#include "esp_err.h"

// ------- Reaction wheel control task -------
// Owns the three reaction wheel motors, one per body axis (X, Y, Z).
// Each wheel spins toward correcting its assigned axis's current
// tilt: a simple bang-bang response driven directly by the sign of
// that axis's Euler angle from orientation_task_get_latest() - not a
// tuned PID/LQR controller yet (that's what the app's LQR tab is
// reserved for).
//
// Caller (main.c) must call orientation_task_start() first - this
// task reads orientation_task_get_latest() every cycle and that
// requires orientation_task's mutex to already exist.
esp_err_t reaction_wheel_task_start(void);

// Per-wheel status published for telemetry every control cycle.
// Angles describe the body axis the wheel corrects (the controller's
// input), not the wheel shaft: target is where the controller is
// driving that axis (always 0 = upright for the bang-bang scheme),
// current is the latest fused angle it acted on.
typedef struct
{
    float rpm;                // measured wheel speed; positive = clockwise
    float target_angle_rad;   // axis angle the controller drives toward
    float current_angle_rad;  // axis angle the controller currently sees
} reaction_wheel_status_t;

typedef struct
{
    reaction_wheel_status_t wheel[3]; // indexed X, Y, Z
} reaction_wheel_telemetry_t;

// Thread-safe copy of the most recently published per-wheel status.
// Returns all zeros until reaction_wheel_task_start() has run.
void reaction_wheel_task_get_telemetry(reaction_wheel_telemetry_t *out);
