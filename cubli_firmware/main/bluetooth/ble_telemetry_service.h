#pragma once

#include "esp_err.h"
#include "host/ble_gap.h"

// ------- BLE telemetry GATT service -------
// Exposes the fused IMU telemetry (quaternion, Euler angles, angular
// velocity) as a single READ + NOTIFY characteristic. Registers itself
// with the NimBLE GATT server - call ble_telemetry_service_init() once,
// after ble_svc_gatt_init() and before the NimBLE host task starts
// (advertising must not begin until services are registered).
//
// Wire format (40 bytes, little-endian, matches imu_telemetry_t field
// order in orientation_task.h so publishing is a direct struct copy):
//   float qw, qx, qy, qz;      // quaternion
//   float roll, pitch, yaw;    // Euler angles, radians
//   float gx, gy, gz;          // angular velocity, rad/s
//
// Service UUID:        5b1e0001-fee7-4c3b-8b3e-1a2b3c4d5e6f
// Characteristic UUID: 5b1e0002-fee7-4c3b-8b3e-1a2b3c4d5e6f
// (must match TELEMETRY_SERVICE_UUID / TELEMETRY_CHARACTERISTIC_UUID in
// the app's services/ble_client.ts)
esp_err_t ble_telemetry_service_init(void);

// ble_manager routes GAP events here so this service knows which
// connection to notify on and whether the central has subscribed.
void ble_telemetry_service_on_connect(uint16_t conn_handle);
void ble_telemetry_service_on_disconnect(void);
void ble_telemetry_service_on_subscribe(const struct ble_gap_event *event);
