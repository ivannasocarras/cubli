#pragma once

#include "esp_err.h"

// ------- Motor characterization (bring-up routine, not flight code) -------
// Drives each reaction wheel through a series of duty steps and prints
// raw encoder-derived wheel speed as CSV on the serial console, for
// offline fitting in MATLAB.
//
// This measures the thing the LQR model depends on. The Simulink model
// takes motor torque (via armature voltage) as its input, but
// motor_set_speed() commands a duty cycle into the Nidec's internal
// driver. If settled speed tracks commanded duty, the wheel is
// effectively speed-controlled, and the controller has to command wheel
// acceleration rather than torque.
//
// Run this INSTEAD OF reaction_wheel_task_start(), never alongside it:
// both own the same three motors, and starting both would configure the
// same LEDC channels and PCNT units twice.
//
// SAFETY: clamp the cube down (or run the wheels off the frame) before
// starting. Wheels are driven to full speed one at a time, and an
// unsecured cube will be thrown by the reaction torque.
//
// The sweep runs once and then stops every motor and deletes its own
// task, so the board goes quiet when it finishes.
esp_err_t motor_characterization_task_start(void);
