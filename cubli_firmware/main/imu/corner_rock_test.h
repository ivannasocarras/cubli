#pragma once

#include "esp_err.h"

// ------- Corner rock test: validate 3D tilt sensing before any control -------
// The vertex counterpart of rock_test.h. Captures the corner balance reference,
// then streams the two-axis tilt (imu/corner_tilt.h) and the raw gyro so
// tools/fit_corner_rock.py can check, by REGRESSION SLOPE, that each tilt rate
// is the derivative of its tilt angle. The edge build lost days to a rate
// channel that correlated with the motion while carrying 14% of it; on the
// corner there are two channels and a frame transform, so this is checked
// before a single wheel is driven.
//
// No motors run and no pins are touched: safe on the assembled cube.
//
// Procedure:
//   1. Flash with CUBLI_MODE = CUBLI_MODE_CORNER_ROCK and open the monitor
//      (start the log with Ctrl+T, Ctrl+L).
//   2. Leave the cube still until "Orientation acquired" (gyro calibration,
//      then ~6 s of acquisition).
//   3. FIRST BOOT ONLY - CAPTURE: stand the cube on the CORNER you intend to
//      balance on and hold it as close to balanced as you can, still, for
//      ~1 s. The reference is saved to NVS. Set CORNER_ROCK_FORCE_RECAPTURE
//      to 1 to redo it (e.g. to switch corners).
//   4. After the "CAPTURED" banner and a 3 s countdown, rock the cube gently
//      on that corner, a few degrees at ~1 Hz, in SEVERAL DIRECTIONS - back
//      and forth along one line, then another at ~90 deg to it, then small
//      circles. Both tilt axes need motion or one of them cannot be fitted.
//      Data scrolls fast; there is nothing to read while it does.
//   5. It stops by itself after 60 s and prints a DONE banner. Stop logging
//      (Ctrl+T, Ctrl+L), then:
//          python tools/fit_corner_rock.py <log>
esp_err_t corner_rock_test_task_start(void);
