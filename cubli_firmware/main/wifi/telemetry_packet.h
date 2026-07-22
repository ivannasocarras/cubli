#pragma once

#include "imu/orientation_task.h"
#include "reaction_wheel_task.h"

// ------- Wire format shared by every telemetry transport -------
// One packed little-endian packet (76 bytes) carrying the fused IMU
// state plus per-reaction-wheel motor status, published verbatim by
// both the BLE characteristic (ble_telemetry_service.c) and the
// WebSocket server (ws_telemetry_server.c) so the app decodes a single
// format regardless of transport (see the app's services/telemetry.ts).
typedef struct __attribute__((packed))
{
    float qw, qx, qy, qz;      // quaternion
    float roll, pitch, yaw;    // Euler angles, radians
    float gx, gy, gz;          // angular velocity, rad/s

    // Per reaction wheel, indexed X, Y, Z (see reaction_wheel_task.h):
    float wheel_rpm[3];         // measured speed; positive = clockwise
    float wheel_target_rad[3];  // axis angle the controller drives toward
    float wheel_current_rad[3]; // axis angle the controller currently sees

    float battery_v;            // 4S pack voltage; 0 = no reading yet
} telemetry_packet_t;

_Static_assert(sizeof(telemetry_packet_t) == 80, "telemetry packet must stay 80 bytes - update the app decoder if this changes");

static inline telemetry_packet_t telemetry_packet_pack(const imu_telemetry_t *telemetry,
                                                       const reaction_wheel_telemetry_t *wheels,
                                                       float battery_v)
{
    telemetry_packet_t packet = {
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
        .battery_v = battery_v,
    };

    for (int i = 0; i < 3; i++)
    {
        packet.wheel_rpm[i]         = wheels->wheel[i].rpm;
        packet.wheel_target_rad[i]  = wheels->wheel[i].target_angle_rad;
        packet.wheel_current_rad[i] = wheels->wheel[i].current_angle_rad;
    }

    return packet;
}
