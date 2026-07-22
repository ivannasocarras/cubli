#pragma once

#include "esp_err.h"

// ------- Battery voltage monitor -------
// Samples the 4S pack voltage through an external resistor divider
// (47k from +BATT to the sense pin, 10k from the sense pin to GND -
// see VBAT_* in pin.h) on ADC1 and publishes a smoothed reading for
// the telemetry transports.
//
// ADC1 is required: ADC2 is unusable while WiFi is active on the
// ESP32-S3, and WiFi is the app's primary telemetry transport.
esp_err_t battery_monitor_start(void);

// Latest smoothed pack voltage in volts. Returns 0.0f until the first
// sample completes (or if battery_monitor_start() failed/never ran),
// which the app treats as "no reading".
float battery_monitor_get_voltage(void);
