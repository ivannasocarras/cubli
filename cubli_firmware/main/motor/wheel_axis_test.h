#pragma once

#include "esp_err.h"

// ------- Wheel axis test: which IMU axis is each wheel on, and which way? ----
// The corner controller needs every wheel's spin axis in the IMU frame, with
// its SIGN (CORNER_WHEEL_AXIS_*_IMU in imu/corner_tilt.h). A wrong axis or sign
// swaps columns of the 3x7 gain matrix and the cube is driven over instead of
// caught - and nothing in the corner rock test can catch it. This measures it.
//
// Physics: spinning a wheel up twists the body the opposite way about that
// wheel's own axis. Put the cube where it can rotate freely about exactly one
// axis and only the wheel lying along that axis can turn it; the direction it
// turns gives the sign.
//
// WHAT THE OPERATOR NEEDS: something the cube can sit on that turns freely -
// a lazy Susan, a cake stand, or a microwave glass plate on its roller ring.
// The cube sits FLAT on it and is free to spin about the vertical, which
// gravity does not resist, so nothing has to balance and nothing falls over.
//
// Why not stand it on an edge instead (tried 2026-09-28, does not work): a
// kick makes ~0.03 N m while gravity restores with ~0.17 N m at a 10 deg lean,
// so a wheel can only move the cube within ~2 deg of balance, and on a hard
// surface a cube only stands unaided within ~0.3 deg of balance. It will not
// stand up at all in practice. The code still accepts that stance if the cube
// somehow is balanced, but the procedure below is the turntable one.
//
// Procedure:
//   1. Flash with CUBLI_MODE = CUBLI_MODE_WHEEL_AXIS. Boot with the cube
//      RESTING STILL (the gyro calibrates at boot) and start the log with
//      Ctrl+T, Ctrl+L. The console explains each step as it goes.
//   2. Put the cube flat on the turntable, any face down, hands off.
//   3. Each kick is announced, then a five second countdown, then the wheel
//      spins for half a second and the cube turns a little. Nothing happens
//      until the cube is still, so there is no hurry.
//   4. When told, turn the cube so a DIFFERENT face is down. Three faces, each
//      pointing along a different axis. Around 8 kicks in total.
//   5. The result prints the three #define lines for corner_tilt.h. Re-check
//      from the log with
//          python tools/fit_wheel_axis.py <log>
//
// SAFETY: wheels are armed only for the half second of each kick, one at a
// time, and disarmed immediately after. The cube stays flat throughout.
esp_err_t wheel_axis_test_task_start(void);
