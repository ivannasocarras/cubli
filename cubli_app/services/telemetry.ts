// Telemetry wire format shared by every transport (BLE and WiFi).
// The firmware publishes one packed little-endian 40-byte packet - see
// cubli_firmware/main/telemetry_packet.h:
//   float qw, qx, qy, qz;      // quaternion
//   float roll, pitch, yaw;    // Euler angles, radians
//   float gx, gy, gz;          // angular velocity, rad/s

export type Telemetry = {
  quaternion: { w: number; x: number; y: number; z: number };
  euler: { roll: number; pitch: number; yaw: number }; // radians
  angularVelocity: { x: number; y: number; z: number }; // rad/s
};

export const TELEMETRY_PACKET_BYTES = 40;

export function decodeTelemetryPacket(bytes: Uint8Array): Telemetry {
  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);

  return {
    quaternion: {
      w: view.getFloat32(0, true),
      x: view.getFloat32(4, true),
      y: view.getFloat32(8, true),
      z: view.getFloat32(12, true),
    },
    euler: {
      roll: view.getFloat32(16, true),
      pitch: view.getFloat32(20, true),
      yaw: view.getFloat32(24, true),
    },
    angularVelocity: {
      x: view.getFloat32(28, true),
      y: view.getFloat32(32, true),
      z: view.getFloat32(36, true),
    },
  };
}
