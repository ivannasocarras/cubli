#pragma once

#include "esp_err.h"

// ------- Brake kick: how hard can this cube jump? -------
// The stand-up maneuver is a momentum dump: spin the wheel to speed, slam
// the Nidec's hard brake (START pin low), and the wheel's momentum kicks the
// body about its resting edge. Whether stand-up is possible AT ALL on this
// hardware comes down to two numbers this mode measures:
//
//   * the brake's deceleration ramp - the dump must complete well inside the
//     pendulum timescale 1/sqrt(a21) ~ 120 ms or gravity eats the impulse
//   * the body rate actually achieved per rad/s of wheel speed dumped,
//     against the k*delta_omega = 0.0059 * 317 ~ 1.9 rad/s prediction
//
// The bar, from the measured plant: swinging up from flat (45 deg) needs
// ~6.3 rad/s at the start of the swing. Prediction says a single full dump
// is ~3.4x short, which would mean pump-up (rocking resonance) or hardware
// (wheel inertia / motor voltage). This measurement decides.
//
// Procedure:
//   1. Flash with CUBLI_MODE = CUBLI_MODE_BRAKE_KICK.
//   2. Put the cube FLAT ON ITS FACE on the floor, in a clear area, oriented
//      so wheel X's spin axis is horizontal. NOT on a table edge - the kick
//      jolts the whole cube and can walk it sideways.
//   3. Capture:  python tools/serial_capture.py COM4 kick.log
//   4. Hands off after the countdown starts. The wheel spins up, holds,
//      brakes; the log carries the whole event at 200 Hz.
//   5. python tools/fit_brake_kick.py kick.log
//
// If pitch kicks NEGATIVE (cube pressed into the floor instead of lifted),
// flip BRAKE_KICK_DIR_CW in brake_kick.c or turn the cube 180 degrees.
esp_err_t brake_kick_task_start(void);
