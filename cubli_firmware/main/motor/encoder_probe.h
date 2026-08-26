#pragma once

#include "esp_err.h"

// ------- Encoder probe (bring-up diagnostic) -------
// Drives each wheel SLOWLY in turn (one at a time) under firmware control and
// prints all three RAW counts a few times a second. The Nidec FG output is
// open-collector and only pulses while the motor is powered and turning, so a
// commanded spin is a far more reliable stimulus than back-driving by hand.
//
//   driven axis' count climbs    -> the encoder + PCNT path works for that axis.
//   driven axis' count stays 0   -> either the wheel isn't turning (drive/power
//                                   problem) or the signal isn't reaching the
//                                   ESP32: FG wire not connected, not powered,
//                                   wrong pin, or needs a stronger pull-up.
//   count goes NEGATIVE          -> DIR line or A/B channels wired backwards on
//                                   that axis (note it - the Phase 2 sign
//                                   convention depends on it).
//
// It arms the interlock and actually spins one real wheel at a time (the other
// two stay braked), so SECURE/CLAMP the motors before running. Requires motor
// power connected - the FG output is dead without it.
esp_err_t encoder_probe_task_start(void);
