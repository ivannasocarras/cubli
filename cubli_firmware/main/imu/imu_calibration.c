#include "imu_calibration.h"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <math.h>
#include <stdbool.h>

static const char *TAG = "IMU_CAL";

// ----------------------------------------------
// ---------- ACCELERATION CALIBRATION ----------
// ----------------------------------------------

// Collect many accelerometer samples and return the average.
// Reduces noise
// IMU must be completely still while this runs.
static esp_err_t get_accel_mean_raw(spi_device_handle_t imu, vec3f_t *mean)
{
    icm20948_raw_data_t raw;

    float sum_x = 0.0f;
    float sum_y = 0.0f;
    float sum_z = 0.0f;

    for (int i = 0; i < IMU_ACCEL_CAL_SAMPLES; i++)
    {
        esp_err_t ret = icm20948_read_raw(imu, &raw);
        if (ret != ESP_OK)
        {
            return ret;
        }

        sum_x += (float)raw.accel.x;
        sum_y += (float)raw.accel.y;
        sum_z += (float)raw.accel.z;

        vTaskDelay(pdMS_TO_TICKS(IMU_ACCEL_SAMPLE_DELAY_MS));
    }

    mean->x = sum_x / IMU_ACCEL_CAL_SAMPLES;
    mean->y = sum_y / IMU_ACCEL_CAL_SAMPLES;
    mean->z = sum_z / IMU_ACCEL_CAL_SAMPLES;

    return ESP_OK;
}

// Find axis that is most aligned with gravity.
// The larget absolute value is the one that is most aligned with gravity
static int dominant_axis(vec3f_t v)
{
    float ax = fabsf(v.x);
    float ay = fabsf(v.y);
    float az = fabsf(v.z);

    if (ax > ay && ax > az)
    {
        return 0; // X
    }
    else if (ay > ax && ay > az)
    {
        return 1; // Y
    }
    else
    {
        return 2; // Z
    }
}

static float get_axis_value(vec3f_t v, int axis)
{
    if (axis == 0) return v.x;
    if (axis == 1) return v.y;
    return v.z;
}

void imu_accel_calibration_set_default(imu_accel_calibration_t *cal)
{
    cal->scale.x = 1.0f;
    cal->scale.y = 1.0f;
    cal->scale.z = 1.0f;

    cal->bias.x = 0.0f;
    cal->bias.y = 0.0f;
    cal->bias.z = 0.0f;
}

/*
 * Accelerometer calibration model:
 *
 * corrected_counts = scale * raw_counts + bias
 *
 * Two known positions needed for each axis:
 *
 * measured_pos -> +gravity => scale * measured_pos + bias = +4096
 * measured_neg -> -gravity => scale * measured_neg + bias = -4096
 *
 * scale = 8192 / (measured_pos - measured_neg)
 *
 * bias = 4096 - scale * measured_pos
 */
esp_err_t imu_calibrate_accelerometer(spi_device_handle_t imu, imu_accel_calibration_t *cal)
{
    float pos[3] = {0.0f, 0.0f, 0.0f};
    float neg[3] = {0.0f, 0.0f, 0.0f};

    bool have_pos[3] = {false, false, false};
    bool have_neg[3] = {false, false, false};

    ESP_LOGI(TAG, "Accelerometer calibration starting.");
    vTaskDelay(pdMS_TO_TICKS(2000));

    for (int i = 0; i < 6; i++)
    {
        ESP_LOGW(TAG, "Position %d/6: place IMU still now.", i + 1);
        vTaskDelay(pdMS_TO_TICKS(3000));

        vec3f_t mean;
        esp_err_t ret = get_accel_mean_raw(imu, &mean);
        if (ret != ESP_OK)
        {
            ESP_LOGE(TAG, "Failed to read accelerometer samples.");
            return ret;
        }

        ESP_LOGI(TAG, "Mean raw accel counts: X=%.2f Y=%.2f Z=%.2f",
                 mean.x, mean.y, mean.z);

        int axis = dominant_axis(mean);
        float val = get_axis_value(mean, axis);

        if (val > 0.0f)
        {
            pos[axis] = val;
            have_pos[axis] = true;

            ESP_LOGI(TAG, "Detected +%c axis.",
                     axis == 0 ? 'X' : axis == 1 ? 'Y' : 'Z');
        }
        else
        {
            neg[axis] = val;
            have_neg[axis] = true;

            ESP_LOGI(TAG, "Detected -%c axis.",
                     axis == 0 ? 'X' : axis == 1 ? 'Y' : 'Z');
        }
    }

    for (int axis = 0; axis < 3; axis++)
    {
        if (!have_pos[axis] || !have_neg[axis])
        {
            ESP_LOGE(TAG, "Calibration failed. Missing + or - position for axis %c.",
                     axis == 0 ? 'X' : axis == 1 ? 'Y' : 'Z');

            return ESP_FAIL;
        }
    }

    cal->scale.x = (2.0f * IMU_ACCEL_1G_COUNTS) / (pos[0] - neg[0]);
    cal->scale.y = (2.0f * IMU_ACCEL_1G_COUNTS) / (pos[1] - neg[1]);
    cal->scale.z = (2.0f * IMU_ACCEL_1G_COUNTS) / (pos[2] - neg[2]);

    cal->bias.x = IMU_ACCEL_1G_COUNTS - cal->scale.x * pos[0];
    cal->bias.y = IMU_ACCEL_1G_COUNTS - cal->scale.y * pos[1];
    cal->bias.z = IMU_ACCEL_1G_COUNTS - cal->scale.z * pos[2];

    ESP_LOGI(TAG, "Accelerometer calibration complete.");

    ESP_LOGI(TAG, "Scale: X=%.6f Y=%.6f Z=%.6f",
             cal->scale.x, cal->scale.y, cal->scale.z);

    ESP_LOGI(TAG, "Bias counts: X=%.3f Y=%.3f Z=%.3f",
             cal->bias.x, cal->bias.y, cal->bias.z);

    return ESP_OK;
}

vec3f_t imu_apply_accel_calibration(const imu_accel_calibration_t *cal, vec3f_t raw_counts)
{
    vec3f_t corrected;

    corrected.x = cal->scale.x * raw_counts.x + cal->bias.x;
    corrected.y = cal->scale.y * raw_counts.y + cal->bias.y;
    corrected.z = cal->scale.z * raw_counts.z + cal->bias.z;

    return corrected;
}

// -------------------------------------------
// ---------- GYROSCOPE CALIBRATION ----------
// -------------------------------------------

void imu_gyro_calibration_set_default(imu_gyro_calibration_t *cal)
{
    cal->bias.x = 0.0f;
    cal->bias.y = 0.0f;
    cal->bias.z = 0.0f;
}

esp_err_t imu_calibrate_gyro(spi_device_handle_t imu, imu_gyro_calibration_t *cal)
{
    icm20948_raw_data_t raw;

    float sum_x = 0.0f;
    float sum_y = 0.0f;
    float sum_z = 0.0f;

    ESP_LOGI(TAG, "Gyroscope calibration starting.");
    ESP_LOGI(TAG, "Keep the IMU completely still.");
    vTaskDelay(pdMS_TO_TICKS(3000));

    for (int i = 0; i < IMU_GYRO_CAL_SAMPLES; i++)
    {
        esp_err_t ret = icm20948_read_raw(imu, &raw);
        if (ret != ESP_OK)
        {
            ESP_LOGE(TAG, "Failed to read gyroscope sample.");
            return ret;
        }

        sum_x += (float)raw.gyro.x;
        sum_y += (float)raw.gyro.y;
        sum_z += (float)raw.gyro.z;

        vTaskDelay(pdMS_TO_TICKS(IMU_GYRO_SAMPLE_DELAY_MS));
    }

    cal->bias.x = sum_x / IMU_GYRO_CAL_SAMPLES;
    cal->bias.y = sum_y / IMU_GYRO_CAL_SAMPLES;
    cal->bias.z = sum_z / IMU_GYRO_CAL_SAMPLES;

    ESP_LOGI(TAG, "Gyroscope calibration complete.");
    ESP_LOGI(TAG, "Gyro bias counts: X=%.3f Y=%.3f Z=%.3f",
             cal->bias.x, cal->bias.y, cal->bias.z);

    return ESP_OK;
}

vec3f_t imu_apply_gyro_calibration(const imu_gyro_calibration_t *cal, vec3f_t raw_counts)
{
    vec3f_t corrected;

    corrected.x = raw_counts.x - cal->bias.x;
    corrected.y = raw_counts.y - cal->bias.y;
    corrected.z = raw_counts.z - cal->bias.z;

    return corrected;
}