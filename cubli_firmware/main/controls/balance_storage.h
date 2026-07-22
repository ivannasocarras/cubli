#pragma once

#include "esp_err.h"

// ------- Balance point persistence (NVS) -------
// The cube balances on an edge, so "upright" is a nonzero Euler reading
// that depends on how the frame, wheels and battery actually sit. It has
// to be measured on the real hardware, not derived.
//
// Storing it here means it is measured once and reused on every boot,
// the same way imu_calibration_storage handles the accel calibration -
// instead of being read off a log and baked in as a rebuild.
//
// nvs_flash_init() must already have been called (main.c does this during
// hardware bring-up) before calling either function.

esp_err_t balance_offset_save(float offset_rad);

// Returns an error (e.g. ESP_ERR_NVS_NOT_FOUND) if nothing has been saved
// yet - callers should fall back to running the capture routine.
esp_err_t balance_offset_load(float *offset_rad);
