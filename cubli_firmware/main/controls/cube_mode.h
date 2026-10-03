#pragma once

#include <stdbool.h>

// ------- Commanded operating mode -------
// What the OPERATOR has asked the cube to do, set from the app over the
// WebSocket link (see ws_telemetry_server.c) and read by whichever control
// task is running. Distinct from balance_task's internal state machine: this
// is the request, that is what the controller is actually doing about it.
//
// IDLE is the safe default and the boot state. It is not merely "the
// controller declines to act" - entering IDLE disarms the motor driver
// interlock (motor_set_armed), so the wheels physically cannot be driven
// until something commands a running mode again.

typedef enum
{
    CUBE_MODE_IDLE = 0,     // motors disarmed; nothing can spin
    CUBE_MODE_BALANCE,      // self-balancing on an EDGE (single-axis LQR)
    CUBE_MODE_CORNER,       // self-balancing on a VERTEX (3 wheels, 2 axes)
} cube_mode_t;

// Thread-safe: written by the WebSocket handler task, read by the control
// task every cycle.
void        cube_mode_set(cube_mode_t mode);
cube_mode_t cube_mode_get(void);

// Parses a mode command from the app, e.g. "MODE=IDLE" / "MODE=BALANCE".
// Returns false (and changes nothing) if the text is not a recognised
// command, so unknown or malformed frames can never move the cube.
bool cube_mode_apply_command(const char *text, int len);

const char *cube_mode_name(cube_mode_t mode);
