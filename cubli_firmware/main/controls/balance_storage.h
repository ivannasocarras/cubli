#pragma once

#include "esp_err.h"
#include "imu_types.h"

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

// ------- Corner balance reference -------
// For balancing on a VERTEX the balance point is not an angle but a
// direction: world up in the sensor frame, measured while the cube is held
// balanced on its corner (see imu/corner_tilt.h). Stored under its own key so
// it can never be confused with the edge's scalar pitch offset.
esp_err_t balance_corner_ref_save(vec3f_t up_ref);
esp_err_t balance_corner_ref_load(vec3f_t *up_ref);
