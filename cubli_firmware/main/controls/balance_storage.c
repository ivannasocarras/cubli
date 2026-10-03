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
// Key deliberately renamed from "offset_rad" (2026-08-23). That key holds a
// balance point captured against euler.ROLL, ~1.53 rad. The tilt axis is now
// euler.PITCH, whose balance point is ~0.80 rad, so applying the old value
// would put theta ~42 deg off at the true balance point - the controller would
// slam the wheel and trip the tilt cutoff instantly. Renaming makes the stale
// value unreadable, so balance_offset_load() returns NVS_NOT_FOUND and the
// CAPTURE state re-measures it against the correct axis.
#define BALANCE_NVS_KEY_OFFSET  "offset_pitch"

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

#define BALANCE_NVS_KEY_CORNER  "corner_up"

esp_err_t balance_corner_ref_save(vec3f_t up_ref)
{
    nvs_handle_t handle;
    esp_err_t ret = nvs_open(BALANCE_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to open NVS namespace: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = nvs_set_blob(handle, BALANCE_NVS_KEY_CORNER, &up_ref, sizeof(up_ref));
    if (ret == ESP_OK)
    {
        ret = nvs_commit(handle);
    }

    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to save corner reference: %s", esp_err_to_name(ret));
    }
    else
    {
        ESP_LOGI(TAG, "Corner reference saved to flash (%.4f, %.4f, %.4f).",
                 up_ref.x, up_ref.y, up_ref.z);
    }

    nvs_close(handle);
    return ret;
}

esp_err_t balance_corner_ref_load(vec3f_t *up_ref)
{
    nvs_handle_t handle;
    esp_err_t ret = nvs_open(BALANCE_NVS_NAMESPACE, NVS_READONLY, &handle);
    if (ret != ESP_OK)
    {
        return ret;
    }

    size_t size = sizeof(*up_ref);
    ret = nvs_get_blob(handle, BALANCE_NVS_KEY_CORNER, up_ref, &size);

    if (ret == ESP_OK && size != sizeof(*up_ref))
    {
        ESP_LOGE(TAG, "Stored corner reference size mismatch (got %u, expected %u).",
                 (unsigned)size, (unsigned)sizeof(*up_ref));
        ret = ESP_ERR_INVALID_SIZE;
    }

    if (ret == ESP_OK)
    {
        ESP_LOGI(TAG, "Corner reference loaded from flash (%.4f, %.4f, %.4f).",
                 up_ref->x, up_ref->y, up_ref->z);
    }

    nvs_close(handle);
    return ret;
}
