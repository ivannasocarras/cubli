import * as base64js from 'base64-js';
import Constants, { ExecutionEnvironment } from 'expo-constants';
import { PermissionsAndroid, Platform } from 'react-native';
import { BleManager, Device, Subscription } from 'react-native-ble-plx';

import { Telemetry, decodeTelemetryPacket } from '@/services/telemetry';

// Must match BLE_DEVICE_NAME in cubli_firmware/main/ble_manager.h
export const DEVICE_NAME = 'cubli';

// Must match the UUIDs in cubli_firmware/main/ble_telemetry_service.h
const TELEMETRY_SERVICE_UUID = '5b1e0001-fee7-4c3b-8b3e-1a2b3c4d5e6f';
const TELEMETRY_CHARACTERISTIC_UUID = '5b1e0002-fee7-4c3b-8b3e-1a2b3c4d5e6f';

const SCAN_TIMEOUT_MS = 10000;

export type { Telemetry } from '@/services/telemetry';

// react-native-ble-plx is a native module with no web implementation -
// constructing it eagerly at import time would crash the web build (and
// Expo Go) as soon as this module loads. Build it lazily, only once
// something actually tries to use Bluetooth.
let manager: BleManager | null = null;

function getManager(): BleManager {
  if (Platform.OS === 'web') {
    throw new Error('Bluetooth is not available on web - run the app on a device with the dev client.');
  }
  // Expo Go ships without the ble-plx native module, so BleManager would
  // throw a cryptic "native module not found" error. Catch it up front
  // with an actionable message instead.
  if (Constants.executionEnvironment === ExecutionEnvironment.StoreClient) {
    throw new Error(
      'Bluetooth is not available in Expo Go. Install the Cubli development build ' +
        '(eas build --profile development) and open the project in it instead.'
    );
  }
  if (!manager) {
    manager = new BleManager();
  }
  return manager;
}

// BLE notifications deliver the shared telemetry packet base64-encoded;
// see services/telemetry.ts for the wire format and size.
export function decodeTelemetry(base64Value: string): Telemetry {
  return decodeTelemetryPacket(base64js.toByteArray(base64Value));
}

// Android requires runtime-granted BLE permissions before scanning.
// API 31+ (S) uses BLUETOOTH_SCAN/BLUETOOTH_CONNECT; older Android ties
// BLE scanning to location permission instead. iOS prompts automatically
// from the Info.plist usage string (set via the app.json config plugin),
// no explicit request call needed.
async function requestAndroidBlePermissions(): Promise<boolean> {
  if (Platform.OS !== 'android') return true;

  if (Number(Platform.Version) >= 31) {
    const result = await PermissionsAndroid.requestMultiple([
      PermissionsAndroid.PERMISSIONS.BLUETOOTH_SCAN,
      PermissionsAndroid.PERMISSIONS.BLUETOOTH_CONNECT,
    ]);
    return (
      result[PermissionsAndroid.PERMISSIONS.BLUETOOTH_SCAN] === PermissionsAndroid.RESULTS.GRANTED &&
      result[PermissionsAndroid.PERMISSIONS.BLUETOOTH_CONNECT] === PermissionsAndroid.RESULTS.GRANTED
    );
  }

  const result = await PermissionsAndroid.request(PermissionsAndroid.PERMISSIONS.ACCESS_FINE_LOCATION);
  return result === PermissionsAndroid.RESULTS.GRANTED;
}

// Scans for a device advertising as DEVICE_NAME, connects, and
// discovers services/characteristics. Throws on permission denial, scan
// timeout, or connection failure.
export async function connectToDevice(): Promise<Device> {
  const bleManager = getManager();

  const permitted = await requestAndroidBlePermissions();
  if (!permitted) {
    throw new Error('Bluetooth permission was not granted.');
  }

  const found = await new Promise<Device>((resolve, reject) => {
    const timeout = setTimeout(() => {
      bleManager.stopDeviceScan();
      reject(new Error(`Timed out looking for "${DEVICE_NAME}".`));
    }, SCAN_TIMEOUT_MS);

    bleManager.startDeviceScan(null, null, (error, scannedDevice) => {
      if (error) {
        clearTimeout(timeout);
        bleManager.stopDeviceScan();
        reject(error);
        return;
      }

      if (scannedDevice?.name === DEVICE_NAME) {
        clearTimeout(timeout);
        bleManager.stopDeviceScan();
        resolve(scannedDevice);
      }
    });
  });

  const connected = await found.connect();
  await connected.discoverAllServicesAndCharacteristics();
  await verifyTelemetryService(connected);
  return connected;
}

// Confirms the connected device actually exposes the telemetry
// characteristic (not just a device that happens to advertise the same
// name) before the app treats the connection as usable.
async function verifyTelemetryService(device: Device): Promise<void> {
  const characteristics = await device.characteristicsForService(TELEMETRY_SERVICE_UUID).catch(() => null);
  const hasTelemetryChar = characteristics?.some(
    (characteristic) => characteristic.uuid.toLowerCase() === TELEMETRY_CHARACTERISTIC_UUID
  );

  if (!hasTelemetryChar) {
    throw new Error(`"${device.name ?? DEVICE_NAME}" does not expose the Cubli telemetry service.`);
  }
}

// Subscribes to telemetry notifications; onTelemetry fires on every
// packet. Returns the subscription so the caller can remove() it on
// disconnect.
export function subscribeTelemetry(device: Device, onTelemetry: (telemetry: Telemetry) => void): Subscription {
  return device.monitorCharacteristicForService(
    TELEMETRY_SERVICE_UUID,
    TELEMETRY_CHARACTERISTIC_UUID,
    (error, characteristic) => {
      if (error || !characteristic?.value) return;
      onTelemetry(decodeTelemetry(characteristic.value));
    }
  );
}

// Fires when the connection drops for any reason (explicit disconnect,
// out of range, board reset).
export function onDeviceDisconnected(device: Device, callback: () => void): Subscription {
  return getManager().onDeviceDisconnected(device.id, () => callback());
}

export async function disconnectDevice(device: Device): Promise<void> {
  await device.cancelConnection();
}
