#pragma once

#include "esp_err.h"

// ------- Swing-step test: measures k = I2/J without opening the cube -------
// The balance model never uses I2 on its own. It only ever uses k = I2/J,
// and k is a RATIO, so it can be measured without knowing either term - no
// scale, no calipers, no disassembly.
//
// Hang the cube from the pivot edge on the same rig used for the I1 pendulum
// swing, with the balancing wheel's rotor FREE. Command that wheel one speed
// step from rest. The reaction torque swings the body, and on the hanging rig
//
//     theta'' = -a21*sin(theta) - (k/T)*(u - w)
//     w'      = (u - w)/T
//
// where a21 comes from the pendulum period and T from the characterization
// fit. Both are already measured, so the swing depends on k alone. This mode
// logs theta, theta_dot and wheel omega at 200 Hz across the step;
// wheel_inertia.m (METHOD='swingstep') inverts it for k.
//
// Why a step and not a brake: the characterization log shows the hard brake
// sheds only ~24% of wheel speed in 0.6 s, which is NOT fast compared with
// the ~0.9 s pendulum period. The impulse form (I2*w0 = J*dtheta_dot) would
// silently lose whatever gravity did during the brake. A step makes no
// impulse assumption - it is fitted against the full dynamics.
//
// Run this INSTEAD OF balance_task_start() / reaction_wheel_task_start():
// they own the same motor, and starting two would configure the same LEDC
// channel and PCNT unit twice. orientation_task_start() must already be
// running - this reads orientation_task_get_latest() every cycle.
//
// SAFETY: the cube HANGS for this test, it is not clamped. It will swing
// tens of degrees. Check the suspension takes the full weight with the
// wheel driving, keep hands clear of the swing arc, and make sure nothing
// is within reach of the cube at the end of its travel. The wheel is armed
// for one step of a few seconds and disarmed immediately afterwards.
esp_err_t swing_step_task_start(void);
