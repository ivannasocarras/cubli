/*
Persists the measured balance point across reboots using NVS, so the
capture procedure only has to be run once instead of on every boot -
mirrors imu_calibration_storage.c for the accel calibration.
*/

#include "balance_storage.h"

#include "nvs.h"
#include "esp_log.h"

static const char *TAG = "BALANCE_STORAGE";

#define BALANCE_NVS_NAMESPACE   "balance"
#define BALANCE_NVS_KEY_OFFSET  "offset_rad"

esp_err_t balance_offset_save(float offset_rad)
{
    nvs_handle_t handle;
    esp_err_t ret = nvs_open(BALANCE_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to open NVS namespace: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = nvs_set_blob(handle, BALANCE_NVS_KEY_OFFSET, &offset_rad, sizeof(offset_rad));
    if (ret == ESP_OK)
    {
        ret = nvs_commit(handle);
    }

    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to save balance offset: %s", esp_err_to_name(ret));
    }
    else
    {
        ESP_LOGI(TAG, "Balance offset saved to flash (%.4f rad).", offset_rad);
    }

    nvs_close(handle);
    return ret;
}

esp_err_t balance_offset_load(float *offset_rad)
{
    nvs_handle_t handle;
    esp_err_t ret = nvs_open(BALANCE_NVS_NAMESPACE, NVS_READONLY, &handle);
    if (ret != ESP_OK)
    {
        // Namespace doesn't exist yet on first boot - expected, not an error.
        return ret;
    }

    size_t size = sizeof(*offset_rad);
    ret = nvs_get_blob(handle, BALANCE_NVS_KEY_OFFSET, offset_rad, &size);

    if (ret == ESP_OK && size != sizeof(*offset_rad))
    {
        ESP_LOGE(TAG, "Stored balance offset size mismatch (got %u, expected %u).",
                 (unsigned)size, (unsigned)sizeof(*offset_rad));
        ret = ESP_ERR_INVALID_SIZE;
    }

    if (ret == ESP_OK)
    {
        ESP_LOGI(TAG, "Balance offset loaded from flash (%.4f rad).", *offset_rad);
    }

    nvs_close(handle);
    return ret;
}
