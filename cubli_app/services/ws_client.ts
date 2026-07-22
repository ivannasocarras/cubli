// WiFi transport: streams telemetry from the Cubli's WebSocket server
// (cubli_firmware/main/ws_telemetry_server.c) instead of BLE. This is
// the only transport that works inside Expo Go, which cannot load the
// react-native-ble-plx native module. The phone and the Cubli must be
// on the same WiFi network.

import { TELEMETRY_PACKET_BYTES, Telemetry, decodeTelemetryPacket } from '@/services/telemetry';

// mDNS name announced by the firmware (see WIFI_MDNS_HOSTNAME in
// wifi_manager.h). Users can override with a raw IP if their network
// blocks mDNS - the firmware logs the IP on the serial monitor.
export const DEFAULT_HOST = 'cubli.local';

const CONNECT_TIMEOUT_MS = 8000;

export type CubeSocket = {
  host: string;
  // Sends a text command to the firmware, e.g. 'MODE=IDLE' / 'MODE=BALANCE'
  // (parsed by cube_mode_apply_command in the firmware). Returns false if the
  // socket isn't open, so callers can tell a dropped command from a sent one
  // rather than assuming the cube got it.
  send: (command: string) => boolean;
  close: () => void;
};

type ConnectCallbacks = {
  onTelemetry: (telemetry: Telemetry) => void;
  onDisconnect: () => void;
};

// Opens ws://<host>/ws and resolves once the socket is open. Binary
// frames are decoded as telemetry packets; onDisconnect fires when the
// connection drops for any reason after a successful open (out of
// range, board reset, WiFi drop) - but not when close() is called.
export function connectToCube(host: string, callbacks: ConnectCallbacks): Promise<CubeSocket> {
  const trimmedHost = host.trim();
  const url = `ws://${trimmedHost}/ws`;

  return new Promise<CubeSocket>((resolve, reject) => {
    let socket: WebSocket;
    try {
      socket = new WebSocket(url);
    } catch {
      reject(new Error(`Invalid cube address: "${trimmedHost}".`));
      return;
    }

    socket.binaryType = 'arraybuffer';

    let opened = false;
    let closedByUser = false;

    const connectTimeout = setTimeout(() => {
      if (!opened) {
        socket.close();
        reject(
          new Error(
            `Could not reach the cube at ${url}. Check that it is powered on and on the same WiFi network.`
          )
        );
      }
    }, CONNECT_TIMEOUT_MS);

    socket.onopen = () => {
      opened = true;
      clearTimeout(connectTimeout);
      resolve({
        host: trimmedHost,
        send: (command: string) => {
          if (socket.readyState !== WebSocket.OPEN) {
            return false;
          }
          try {
            socket.send(command);
            return true;
          } catch {
            return false;
          }
        },
        close: () => {
          closedByUser = true;
          socket.close();
        },
      });
    };

    socket.onmessage = (event) => {
      if (!(event.data instanceof ArrayBuffer) || event.data.byteLength !== TELEMETRY_PACKET_BYTES) {
        return;
      }
      callbacks.onTelemetry(decodeTelemetryPacket(new Uint8Array(event.data)));
    };

    socket.onerror = () => {
      // onclose always follows onerror; connection-phase failures are
      // handled there (or by the timeout), so nothing to do here.
    };

    socket.onclose = () => {
      clearTimeout(connectTimeout);
      if (!opened) {
        reject(
          new Error(
            `Could not reach the cube at ${url}. Check that it is powered on and on the same WiFi network.`
          )
        );
        return;
      }
      if (!closedByUser) {
        callbacks.onDisconnect();
      }
    };
  });
}
