#pragma once

#include "esp_err.h"

// ------- WiFi bring-up (station mode) -------
// Joins the network configured via menuconfig (Cubli configuration ->
// WiFi SSID / password), retries forever on disconnect, and announces
// the board over mDNS as "cubli.local" so the app can find it without
// knowing the IP. The assigned IP is also logged on every (re)connect
// for manual entry.
//
// Like BLE, WiFi is best-effort telemetry transport: a failure here
// must never take down orientation or motor control, so callers should
// log (not ESP_ERROR_CHECK) the result.
// nvs_flash_init() must already have been called before this (the WiFi
// driver stores PHY calibration data in NVS).
#define WIFI_MDNS_HOSTNAME "cubli"

esp_err_t wifi_manager_init(void);
