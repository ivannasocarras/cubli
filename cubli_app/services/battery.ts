// 4S LiPo pack model shared by the header pill and the sensor tab's
// battery card. Percentage is a linear approximation between "land it
// now" (3.3 V/cell) and full charge (4.2 V/cell) - good enough for a
// glanceable gauge, not a fuel-gauge-grade estimate.

export const BATTERY_CELLS = 4;
export const BATTERY_FULL_V = 4.2 * BATTERY_CELLS; // 16.8
export const BATTERY_EMPTY_V = 3.3 * BATTERY_CELLS; // 13.2

// Recharge threshold: below 3.5 V/cell, sag under motor load starts
// risking brownouts, so this is where the UI flips to "recharge".
export const BATTERY_RECHARGE_V = 3.5 * BATTERY_CELLS; // 14.0

// The firmware reports 0 before its first ADC sample, and a floating
// (unwired) sense pin reads implausibly low - treat both as "no data".
export function hasBatteryReading(volts: number): boolean {
  return volts > 5;
}

// 0..1 state of charge.
export function batteryFraction(volts: number): number {
  return Math.max(0, Math.min(1, (volts - BATTERY_EMPTY_V) / (BATTERY_FULL_V - BATTERY_EMPTY_V)));
}

export function batteryIconName(fraction: number): 'battery-dead' | 'battery-half' | 'battery-full' {
  if (fraction < 0.15) return 'battery-dead';
  if (fraction < 0.6) return 'battery-half';
  return 'battery-full';
}
