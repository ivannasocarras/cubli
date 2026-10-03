#pragma once

#include "esp_err.h"

// ------- Processor-in-the-loop harness -------
// Runs the REAL control laws against a cube simulated in MATLAB, over the
// console serial port. MATLAB integrates the plant, sends the state, and this
// replies with what the wheels should do. Both builds are supported:
//
//   EDGE   (balance_control.c, one wheel)        pil_edge_balance.m
//   CORNER (corner_balance_control.c, three)     pil_corner_balance.m
//
// The exact line formats, and a gain-echo request that compares the firmware's
// corner gain matrix against MATLAB's element by element, are documented in
// controls/pil_protocol.h - which holds the request/reply logic as a pure
// function and is host-tested by tools/test_pil_protocol.c.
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
