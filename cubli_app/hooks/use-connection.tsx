import Constants, { ExecutionEnvironment } from 'expo-constants';
import React, { createContext, useCallback, useContext, useRef, useState } from 'react';
import { Platform } from 'react-native';
import { Device, Subscription } from 'react-native-ble-plx';

import {
  DEVICE_NAME,
  connectToDevice,
  disconnectDevice,
  onDeviceDisconnected,
  subscribeTelemetry,
} from '@/services/ble_client';
import { Telemetry } from '@/services/telemetry';
import { CubeSocket, DEFAULT_HOST, connectToCube } from '@/services/ws_client';

// How long to wait for the first telemetry packet after the link is
// confirmed before giving up. A successful connection (BLE GATT or
// WebSocket open) doesn't guarantee the firmware is actually publishing
// data, so "connected" isn't shown until a real packet proves it.
const VERIFY_TELEMETRY_TIMEOUT_MS = 5000;

// When the cube is switched off (or the battery dies), the transports
// don't reliably notice: a powered-off peer sends no TCP FIN/RST, so
// the WebSocket's onclose may never fire. Telemetry streams at ~30 Hz,
// so this much silence on an established connection can only mean the
// link is dead - force a disconnect so the UI reflects reality.
const TELEMETRY_WATCHDOG_MS = 4000;

// Telemetry arrives at ~30 Hz, and every setTelemetry re-renders every
// card that consumes this context. During fast movement all displayed
// values change on every packet, which floods the JS thread and makes
// the UI freeze and then jump to catch up. Coalescing to ~15 Hz (always
// showing only the newest packet) keeps rendering smooth without
// touching the network rate.
const TELEMETRY_UI_INTERVAL_MS = 66;

// Expo Go ships without the ble-plx native module, and web has no BLE
// at all - on those platforms only the WiFi transport can work.
export const BLE_AVAILABLE =
  Platform.OS !== 'web' && Constants.executionEnvironment !== ExecutionEnvironment.StoreClient;

export type ConnectionStatus = 'connected' | 'connecting' | 'disconnected';
export type Transport = 'ble' | 'wifi';

type ConnectionContextValue = {
  status: ConnectionStatus;
  deviceName: string | null;
  telemetry: Telemetry | null;
  error: string | null;
  transport: Transport;
  setTransport: (transport: Transport) => void;
  host: string;
  setHost: (host: string) => void;
  connect: () => void;
  disconnect: () => void;
  // Sends a command to the cube (e.g. 'MODE=IDLE'). Only the WiFi transport
  // carries commands today - BLE telemetry is notify-only - so this returns
  // false over BLE, letting callers surface that rather than silently
  // believing the cube obeyed.
  sendCommand: (command: string) => boolean;
};

const ConnectionContext = createContext<ConnectionContextValue | undefined>(undefined);

export function ConnectionProvider({ children }: { children: React.ReactNode }) {
  const [status, setStatus] = useState<ConnectionStatus>('disconnected');
  const [deviceName, setDeviceName] = useState<string | null>(null);
  const [telemetry, setTelemetry] = useState<Telemetry | null>(null);
  const [error, setError] = useState<string | null>(null);
  const [transport, setTransport] = useState<Transport>(BLE_AVAILABLE ? 'ble' : 'wifi');
  const [host, setHost] = useState(DEFAULT_HOST);

  const deviceRef = useRef<Device | null>(null);
  const socketRef = useRef<CubeSocket | null>(null);
  const telemetrySubRef = useRef<Subscription | null>(null);
  const disconnectSubRef = useRef<Subscription | null>(null);
  const watchdogRef = useRef<ReturnType<typeof setTimeout> | null>(null);
  const pendingTelemetryRef = useRef<Telemetry | null>(null);
  const telemetryFlushRef = useRef<ReturnType<typeof setTimeout> | null>(null);

  // Store the newest packet and flush it to React state at most once
  // per TELEMETRY_UI_INTERVAL_MS. Packets between flushes are simply
  // superseded - for a live readout only the latest value matters.
  const publishTelemetry = useCallback((next: Telemetry) => {
    pendingTelemetryRef.current = next;
    if (telemetryFlushRef.current) return;
    telemetryFlushRef.current = setTimeout(() => {
      telemetryFlushRef.current = null;
      if (pendingTelemetryRef.current) {
        setTelemetry(pendingTelemetryRef.current);
      }
    }, TELEMETRY_UI_INTERVAL_MS);
  }, []);

  const cleanupSubscriptions = useCallback(() => {
    if (watchdogRef.current) {
      clearTimeout(watchdogRef.current);
      watchdogRef.current = null;
    }
    // Cancel any pending flush so a stale packet can't repopulate the
    // UI after a disconnect already cleared it.
    if (telemetryFlushRef.current) {
      clearTimeout(telemetryFlushRef.current);
      telemetryFlushRef.current = null;
    }
    pendingTelemetryRef.current = null;
    telemetrySubRef.current?.remove();
    telemetrySubRef.current = null;
    disconnectSubRef.current?.remove();
    disconnectSubRef.current = null;
    deviceRef.current = null;
    socketRef.current = null;
  }, []);

  // Fires when an established connection goes silent: tear everything
  // down and surface why, exactly as if the transport had reported the
  // drop itself.
  const handleTelemetryLost = useCallback(() => {
    const device = deviceRef.current;
    const socket = socketRef.current;
    cleanupSubscriptions();
    setStatus('disconnected');
    setDeviceName(null);
    setTelemetry(null);
    setError('Lost contact with the cube - it may have been powered off.');
    if (device) {
      disconnectDevice(device).catch(() => {});
    }
    socket?.close();
  }, [cleanupSubscriptions]);

  // Called on every telemetry packet: push the deadline back. If no
  // packet arrives for TELEMETRY_WATCHDOG_MS, the link is declared dead.
  const armTelemetryWatchdog = useCallback(() => {
    if (watchdogRef.current) clearTimeout(watchdogRef.current);
    watchdogRef.current = setTimeout(handleTelemetryLost, TELEMETRY_WATCHDOG_MS);
  }, [handleTelemetryLost]);

  const disconnect = useCallback(() => {
    const device = deviceRef.current;
    const socket = socketRef.current;
    cleanupSubscriptions();
    setStatus('disconnected');
    setDeviceName(null);
    setTelemetry(null);
    if (device) {
      disconnectDevice(device).catch(() => {});
    }
    socket?.close();
  }, [cleanupSubscriptions]);

  const connectBle = useCallback(() => {
    connectToDevice()
      .then((device) => {
        deviceRef.current = device;
        setDeviceName(device.name ?? DEVICE_NAME);
        // Stays 'connecting' - the BLE link and service are confirmed,
        // but "connected" isn't reported until the first telemetry
        // packet actually arrives (see verifyTimeout below).

        let verified = false;
        const verifyTimeout = setTimeout(() => {
          if (verified) return;
          cleanupSubscriptions();
          disconnectDevice(device).catch(() => {});
          setStatus('disconnected');
          setDeviceName(null);
          setError(`Connected to "${device.name ?? DEVICE_NAME}" but received no telemetry.`);
        }, VERIFY_TELEMETRY_TIMEOUT_MS);

        telemetrySubRef.current = subscribeTelemetry(device, (nextTelemetry) => {
          if (!verified) {
            verified = true;
            clearTimeout(verifyTimeout);
            setStatus('connected');
          }
          publishTelemetry(nextTelemetry);
          armTelemetryWatchdog();
        });

        disconnectSubRef.current = onDeviceDisconnected(device, () => {
          clearTimeout(verifyTimeout);
          cleanupSubscriptions();
          setStatus('disconnected');
          setDeviceName(null);
          setTelemetry(null);
        });
      })
      .catch((err: Error) => {
        cleanupSubscriptions();
        setStatus('disconnected');
        setError(err.message);
      });
  }, [cleanupSubscriptions, armTelemetryWatchdog, publishTelemetry]);

  const connectWifi = useCallback(
    (targetHost: string) => {
      let verified = false;
      let verifyTimeout: ReturnType<typeof setTimeout> | null = null;

      connectToCube(targetHost, {
        onTelemetry: (nextTelemetry) => {
          if (!verified) {
            verified = true;
            if (verifyTimeout) clearTimeout(verifyTimeout);
            setStatus('connected');
          }
          publishTelemetry(nextTelemetry);
          armTelemetryWatchdog();
        },
        onDisconnect: () => {
          if (verifyTimeout) clearTimeout(verifyTimeout);
          cleanupSubscriptions();
          setStatus('disconnected');
          setDeviceName(null);
          setTelemetry(null);
        },
      })
        .then((socket) => {
          socketRef.current = socket;
          setDeviceName(socket.host);
          // Same rule as BLE: the socket being open only proves the
          // network path, not that telemetry is flowing.
          verifyTimeout = setTimeout(() => {
            if (verified) return;
            socket.close();
            cleanupSubscriptions();
            setStatus('disconnected');
            setDeviceName(null);
            setError(`Connected to ${socket.host} but received no telemetry.`);
          }, VERIFY_TELEMETRY_TIMEOUT_MS);
        })
        .catch((err: Error) => {
          cleanupSubscriptions();
          setStatus('disconnected');
          setError(err.message);
        });
    },
    [cleanupSubscriptions, armTelemetryWatchdog, publishTelemetry]
  );

  const connect = useCallback(() => {
    if (status === 'connecting' || status === 'connected') return;

    setStatus('connecting');
    setError(null);

    if (transport === 'ble') {
      connectBle();
    } else {
      connectWifi(host);
    }
  }, [status, transport, host, connectBle, connectWifi]);

  const sendCommand = useCallback((command: string) => {
    return socketRef.current?.send(command) ?? false;
  }, []);

  return (
    <ConnectionContext.Provider
      value={{
        status,
        deviceName,
        telemetry,
        error,
        transport,
        setTransport,
        host,
        setHost,
        connect,
        disconnect,
        sendCommand,
      }}>
      {children}
    </ConnectionContext.Provider>
  );
}

export function useConnection() {
  const context = useContext(ConnectionContext);
  if (!context) {
    throw new Error('useConnection must be used within a ConnectionProvider');
  }
  return context;
}
