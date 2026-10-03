#pragma once

#include <stdbool.h>
#include <stddef.h>

// ------- PIL wire protocol, as a pure function -------
// The request/reply logic of the processor-in-the-loop harness, with no UART,
// no RTOS and no stdio, so the whole protocol can be exercised on a host
// (tools/test_pil_protocol.c) before MATLAB is ever involved. pil_harness.c is
// the thin serial loop around this.
//
// Lines (all newline-terminated on the wire; this function takes one line):
//
//   EDGE, single axis - balance_control.c
//     host  -> board :  PILQ,<theta>,<theta_dot>,<omega>
//     board -> host  :  PILR,<omega_cmd>,<effort_pct>,<dir_cw>,<stopped>
//
//   CORNER, two axes and three wheels - corner_balance_control.c
//     host  -> board :  PILQC,<th1>,<th2>,<r1>,<r2>,<w1>,<w2>,<w3>
//     board -> host  :  PILRC,<u1>,<u2>,<u3>,<e1>,<e2>,<e3>,
//                             <d1>,<d2>,<d3>,<s1>,<s2>,<s3>
//     All corner quantities are in the model's SIGNED WHEEL coordinates, the
//     frame corner_balance_model.m designed the gain in, so the host does not
//     need to know which physical corner anything is on.
//
//   Gain echo, so a transcription error is caught directly instead of being
//   inferred from diverging trajectories:
//     host  -> board :  PILGC
//     board -> host  :  PILKC,<21 gains, row-major 3x7>
//
//   Sync:
//     host  -> board :  PILPING   ->   PILREADY
//
// The exchange is a synchronous handshake, so nothing runs in real time: the
// host blocks for each reply, then advances its own clock by Ts. That takes all
// timing pressure off the serial link - and is also why PIL validates the
// control MATHS only, never timing, jitter or the driver.

// The only state the protocol carries between lines: the latched direction,
// exactly as the real tasks keep it.
typedef struct
{
    bool edge_dir_cw;
    bool corner_dir_cw[3];
} pil_state_t;

void pil_state_init(pil_state_t *st);

// Handles one input line. Returns true if `out` was filled with a reply line
// (no trailing newline); false if the line needs no reply (console noise).
bool pil_handle_line(const char *line, pil_state_t *st, char *out, size_t out_len);
