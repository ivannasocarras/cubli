#pragma once

#include "esp_err.h"

// ------- WebSocket telemetry server -------
// Serves the fused IMU telemetry over WiFi so the phone app can stream
// it without Bluetooth (Expo Go cannot use BLE). Runs an HTTP server on
// port 80 with a single WebSocket endpoint:
//
//   ws://<board-ip>/ws   (or ws://cubli.local/ws via mDNS)
//
// Every connected client receives the same 40-byte binary packet as the
// BLE characteristic (see telemetry_packet.h) at ~30 Hz. No commands
// are accepted yet - inbound frames are ignored (PING/CLOSE are handled
// by esp_http_server itself).
//
// Safe to call before WiFi is up: the server binds to 0.0.0.0 and
// simply has no clients until the network comes up. Best-effort like
// BLE - a failure here must never take down orientation or motor
// control.
//
// Requires CONFIG_HTTPD_WS_SUPPORT=y (set in sdkconfig).
esp_err_t ws_telemetry_server_start(void);
