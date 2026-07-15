#pragma once

#include "imu/orientation_task.h"

// ------- Wire format shared by every telemetry transport -------
// One packed little-endian packet (40 bytes) carrying the fused IMU
// state, published verbatim by both the BLE characteristic
// (ble_telemetry_service.c) and the WebSocket server
// (ws_telemetry_server.c) so the app decodes a single format
// regardless of transport (see the app's services/telemetry.ts).
typedef struct __attribute__((packed))
{
    float qw, qx, qy, qz;      // quaternion
    float roll, pitch, yaw;    // Euler angles, radians
    float gx, gy, gz;          // angular velocity, rad/s
} telemetry_packet_t;

_Static_assert(sizeof(telemetry_packet_t) == 40, "telemetry packet must stay 40 bytes - update the app decoder if this changes");

static inline telemetry_packet_t telemetry_packet_pack(const imu_telemetry_t *telemetry)
{
    return (telemetry_packet_t){
        .qw = telemetry->quaternion.w,
        .qx = telemetry->quaternion.x,
        .qy = telemetry->quaternion.y,
        .qz = telemetry->quaternion.z,
        .roll = telemetry->euler.roll,
        .pitch = telemetry->euler.pitch,
        .yaw = telemetry->euler.yaw,
        .gx = telemetry->angular_velocity_rads.x,
        .gy = telemetry->angular_velocity_rads.y,
        .gz = telemetry->angular_velocity_rads.z,
    };
}
