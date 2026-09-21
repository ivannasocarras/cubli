#pragma once

#include "esp_err.h"

// ------- Rock test: which gyro axis is the tilt rate? -------
// Streams the fused Euler angles and all three RAW gyro axes side by side,
// so the balance-axis rate channel can be identified by REGRESSION SLOPE
// instead of correlation.
//
// Why this exists: the 2026-08-23 axis study picked -gz as the pitch rate
// because it correlated at -0.881 with the pitch motion. Correlation is
// scale-blind: a few percent of cross-axis leakage correlates just as well
// as the real signal while carrying none of the magnitude. The 2026-08-25
// balance logs proved it - during a fall at ~1.4 rad/s, -gz read +/-0.07.
// The damping term of the LQR was multiplying noise.
//
// Procedure:
//   1. Flash with CUBLI_MODE = CUBLI_MODE_ROCK_TEST. No motors run.
//   2. Capture the console:  python tools/serial_capture.py COM4 rock.log
//   3. Stand the cube on its BALANCE EDGE, hold it near the balance point,
//      and rock it gently a few degrees about that edge for ~30 s. Slow,
//      deliberate rocking (~1 Hz) beats fast shaking: the fused angle lags
//      fast motion, and the fit compares gyro against d(angle)/dt.
//   4. python tools/fit_rock_test.py rock.log
//      It prints the slope of every gyro axis against d(pitch)/dt and the
//      exact BALANCE_RATE macro to paste into balance_task.c.
esp_err_t rock_test_task_start(void);
