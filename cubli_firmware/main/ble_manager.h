#pragma once

#include "esp_err.h"

#define BLE_DEVICE_NAME   "cubli"

// ------- BLE bring-up (NimBLE) -------
// Initializes the NimBLE host stack, sets the device name, registers
// the telemetry GATT service (see ble_telemetry_service.h), and starts
// undirected connectable advertising so a phone can discover and
// connect to this board.
// nvs_flash_init() must already have been called before this
// (NimBLE uses NVS for PHY calibration data).
esp_err_t ble_manager_init(void);
