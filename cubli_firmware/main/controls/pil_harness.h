#pragma once

#include "esp_err.h"

// ------- Processor-in-the-loop harness -------
// Runs the REAL control law (balance_control.c) against a cube simulated in
// MATLAB, over the console serial port. MATLAB integrates the plant, sends the
// state, and this replies with what the wheel should do:
//
//   host -> board :  PILQ,<theta>,<theta_dot>,<omega>\n
//   board -> host :  PILR,<omega_cmd>,<effort_pct>,<dir_cw>,<stopped>\n
//
// Because the exchange is a synchronous handshake, nothing has to run in real
// time - MATLAB blocks for each reply and then advances its own clock by Ts.
// That removes all timing pressure from the serial link.
//
// This is what validates the firmware maths without the cube: if the PIL
// trajectory matches the pure-MATLAB one, the C implementation of the gains,
// signs, clamping and speed mapping is correct. It does NOT validate timing,
// jitter, encoder quantization or the motor driver - those need hardware.
//
// Touches no motors at all, so it is safe to run on a bare board.
//
// Run this INSTEAD OF the other motor modes (see CUBLI_MODE in main.c). It
// owns stdin, so nothing else should be reading the console while it runs.
esp_err_t pil_harness_task_start(void);
