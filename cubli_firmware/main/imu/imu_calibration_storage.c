/*
Persists accelerometer calibration (scale + bias) across reboots
using NVS, so the 6-position calibration procedure only has to be
run once instead of on every boot.
*/

#include "imu_calibration_storage.h"

#include "nvs.h"
#include "esp_log.h"

static const char *TAG = "IMU_CAL_STORAGE";

#define IMU_CAL_NVS_NAMESPACE   "imu_cal"
#define IMU_CAL_NVS_KEY_ACCEL   "accel"

esp_err_t imu_accel_calibration_save(const imu_accel_calibration_t *cal)
{
    nvs_handle_t handle;
    esp_err_t ret = nvs_open(IMU_CAL_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to open NVS namespace: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = nvs_set_blob(handle, IMU_CAL_NVS_KEY_ACCEL, cal, sizeof(*cal));
    if (ret == ESP_OK)
    {
        ret = nvs_commit(handle);
    }

    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to save accel calibration: %s", esp_err_to_name(ret));
    }
    else
    {
        ESP_LOGI(TAG, "Accel calibration saved to flash.");
    }

    nvs_close(handle);
    return ret;
}

esp_err_t imu_accel_calibration_load(imu_accel_calibration_t *cal)
{
    nvs_handle_t handle;
    esp_err_t ret = nvs_open(IMU_CAL_NVS_NAMESPACE, NVS_READONLY, &handle);
    if (ret != ESP_OK)
    {
        // Namespace doesn't exist yet on first boot - expected, not an error.
        return ret;
    }

    size_t size = sizeof(*cal);
    ret = nvs_get_blob(handle, IMU_CAL_NVS_KEY_ACCEL, cal, &size);

    if (ret == ESP_OK && size != sizeof(*cal))
    {
        ESP_LOGE(TAG, "Stored accel calibration size mismatch (got %u, expected %u).",
                 (unsigned)size, (unsigned)sizeof(*cal));
        ret = ESP_ERR_INVALID_SIZE;
    }

    if (ret == ESP_OK)
    {
        ESP_LOGI(TAG, "Accel calibration loaded from flash.");
    }

    nvs_close(handle);
    return ret;
}
