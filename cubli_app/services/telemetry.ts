// Telemetry wire format shared by every transport (BLE and WiFi).
// The firmware publishes one packed little-endian 80-byte packet - see
// cubli_firmware/main/telemetry_packet.h:
//   float qw, qx, qy, qz;           // quaternion
//   float roll, pitch, yaw;         // Euler angles, radians
//   float gx, gy, gz;               // angular velocity, rad/s
//   float wheel_rpm[3];             // per wheel X/Y/Z; positive = clockwise
//   float wheel_target_rad[3];      // axis angle the controller drives toward
//   float wheel_current_rad[3];     // axis angle the controller currently sees
//   float battery_v;                // 4S pack voltage; 0 = no reading yet

export type MotorTelemetry = {
  rpm: number; // signed; positive = clockwise, negative = counter-clockwise
  targetAngle: number; // radians
  currentAngle: number; // radians
};

export type Telemetry = {
  quaternion: { w: number; x: number; y: number; z: number };
  euler: { roll: number; pitch: number; yaw: number }; // radians
  angularVelocity: { x: number; y: number; z: number }; // rad/s
  motors: { x: MotorTelemetry; y: MotorTelemetry; z: MotorTelemetry };
  batteryVoltage: number; // volts; 0 = firmware has no reading yet
};

export const TELEMETRY_PACKET_BYTES = 80;

function decodeMotor(view: DataView, index: number): MotorTelemetry {
  return {
    rpm: view.getFloat32(40 + index * 4, true),
    targetAngle: view.getFloat32(52 + index * 4, true),
    currentAngle: view.getFloat32(64 + index * 4, true),
  };
}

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
    motors: {
      x: decodeMotor(view, 0),
      y: decodeMotor(view, 1),
      z: decodeMotor(view, 2),
    },
    batteryVoltage: view.getFloat32(76, true),
  };
}
