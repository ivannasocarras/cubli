/*
Battery voltage monitor: reads the 4S pack voltage through the external
resistor divider (see VBAT_* in pin.h) on ADC1 and publishes a smoothed
reading. A dedicated low-rate task owns the ADC handle so the telemetry
transports never touch the ADC concurrently - they just copy the latest
published float, same pattern as orientation_task and
reaction_wheel_task.
*/

#include "battery_monitor.h"

#include "pin.h"

#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_log.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "BATTERY_MONITOR";

#define BATTERY_MONITOR_TASK_STACK_SIZE  2560
#define BATTERY_MONITOR_TASK_PRIORITY    3
#define BATTERY_MONITOR_PERIOD_MS        500     // 2 Hz - pack voltage moves slowly

// Motor load spikes make single ADC reads jumpy: average a burst per
// cycle, then EMA across cycles so the app shows a steady value.
#define BATTERY_MONITOR_SAMPLES_PER_READ 16
#define BATTERY_MONITOR_FILTER_ALPHA     0.3f

static adc_oneshot_unit_handle_t s_adc_unit;
static adc_cali_handle_t         s_adc_cali;    // NULL if calibration unavailable

// Single writer (the monitor task), word-sized and aligned, so readers
// can copy it without a mutex.
static volatile float s_voltage;

static float battery_monitor_sample_volts(void)
{
    int   sum_mv = 0;
    int   good_samples = 0;

    for (int i = 0; i < BATTERY_MONITOR_SAMPLES_PER_READ; i++)
    {
        int raw;
        if (adc_oneshot_read(s_adc_unit, VBAT_ADC_CHANNEL, &raw) != ESP_OK)
        {
            continue;
        }

        int mv;
        if (s_adc_cali != NULL && adc_cali_raw_to_voltage(s_adc_cali, raw, &mv) == ESP_OK)
        {
            sum_mv += mv;
        }
        else
        {
            // No calibration: fall back to the nominal 12dB full-scale
            // mapping (raw/4095 * 3100mV). Less accurate but usable.
            sum_mv += (raw * 3100) / 4095;
        }
        good_samples++;
    }

    if (good_samples == 0)
    {
        return -1.0f;
    }

    float pin_volts = ((float)sum_mv / good_samples) / 1000.0f;
    return pin_volts * VBAT_DIVIDER_RATIO;
}

static void battery_monitor_task_fn(void *arg)
{
    (void)arg;
    float filtered = 0.0f;

    while (1)
    {
        float volts = battery_monitor_sample_volts();
        if (volts >= 0.0f)
        {
            // Seed the filter with the first real reading so the app
            // doesn't watch the value crawl up from zero.
            if (filtered == 0.0f)
            {
                filtered = volts;
            }
            filtered += BATTERY_MONITOR_FILTER_ALPHA * (volts - filtered);
            s_voltage = filtered;
        }

        vTaskDelay(pdMS_TO_TICKS(BATTERY_MONITOR_PERIOD_MS));
    }
}

esp_err_t battery_monitor_start(void)
{
    adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id = VBAT_ADC_UNIT,
    };
    esp_err_t ret = adc_oneshot_new_unit(&unit_cfg, &s_adc_unit);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to init ADC unit: %s", esp_err_to_name(ret));
        return ret;
    }

    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten    = ADC_ATTEN_DB_12,     // full range ~3.1V at the pin
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    ret = adc_oneshot_config_channel(s_adc_unit, VBAT_ADC_CHANNEL, &chan_cfg);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to config ADC channel: %s", esp_err_to_name(ret));
        return ret;
    }

    // ESP32-S3 supports curve-fitting calibration; without it the
    // nominal mapping in battery_monitor_sample_volts() still works.
    adc_cali_curve_fitting_config_t cali_cfg = {
        .unit_id  = VBAT_ADC_UNIT,
        .chan     = VBAT_ADC_CHANNEL,
        .atten    = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    if (adc_cali_create_scheme_curve_fitting(&cali_cfg, &s_adc_cali) != ESP_OK)
    {
        s_adc_cali = NULL;
        ESP_LOGW(TAG, "ADC calibration unavailable - using nominal conversion.");
    }

    BaseType_t ok = xTaskCreate(battery_monitor_task_fn, "battery_monitor",
                                 BATTERY_MONITOR_TASK_STACK_SIZE, NULL,
                                 BATTERY_MONITOR_TASK_PRIORITY, NULL);
    if (ok != pdPASS)
    {
        ESP_LOGE(TAG, "Failed to create battery monitor task.");
        return ESP_ERR_NO_MEM;
    }

    return ESP_OK;
}

float battery_monitor_get_voltage(void)
{
    return s_voltage;
}
