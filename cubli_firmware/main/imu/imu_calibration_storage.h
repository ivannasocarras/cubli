#pragma once

#include "esp_err.h"
#include "imu_calibration.h"

// ------- Accelerometer calibration persistence (NVS) -------
// Lets the 6-position accelerometer calibration be measured once
// and reused on every subsequent boot instead of being re-run
// every time.
// nvs_flash_init() must already have been called (main.c does this
// as part of hardware bring-up) before calling either function here.

esp_err_t imu_accel_calibration_save(const imu_accel_calibration_t *cal);

// Returns an error (e.g. ESP_ERR_NVS_NOT_FOUND) if nothing has been
// saved yet - callers should fall back to running calibration.
esp_err_t imu_accel_calibration_load(imu_accel_calibration_t *cal);
