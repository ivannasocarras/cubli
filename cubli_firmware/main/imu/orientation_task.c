/*
Orientation task: the one place that ties the IMU driver, calibration,
unit conversion, and sensor fusion together.

Each loop iteration:
  1. Read raw accel/gyro counts (icm20948_read_raw).
  2. Apply calibration (imu_apply_accel_calibration / imu_apply_gyro_calibration).
  3. Convert to physical units - accel to g, gyro to rad/s.
  4. Feed both into the Madgwick filter to update the orientation quaternion.
  5. Convert the quaternion to Euler angles and publish it behind a
     mutex for other tasks to read.
*/

#include "orientation_task.h"

#include "icm20948.h"
#include "imu_unit_conversion.h"
#include "orientation/madgwick.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

static const char *TAG = "ORIENTATION_TASK";

static spi_device_handle_t     s_imu;
static imu_accel_calibration_t s_accel_cal;
static imu_gyro_calibration_t  s_gyro_cal;

static SemaphoreHandle_t s_mutex;
static quaternion_t      s_quaternion;    // Madgwick's running state
static imu_telemetry_t   s_latest;        // published each loop

static void orientation_task_fn(void *arg)
{
    int64_t last_us = esp_timer_get_time();

    while (1)
    {
        icm20948_raw_data_t raw;
        esp_err_t ret = icm20948_read_raw(s_imu, &raw);

        if (ret == ESP_OK)
        {
            vec3f_t accel_counts = { (float)raw.accel.x, (float)raw.accel.y, (float)raw.accel.z };
            vec3f_t gyro_counts  = { (float)raw.gyro.x,  (float)raw.gyro.y,  (float)raw.gyro.z  };

            vec3f_t accel_corrected = imu_apply_accel_calibration(&s_accel_cal, accel_counts);
            vec3f_t gyro_corrected  = imu_apply_gyro_calibration(&s_gyro_cal, gyro_counts);

            vec3f_t accel_g    = imu_accel_counts_to_g(accel_corrected);
            vec3f_t gyro_dps   = imu_gyro_counts_to_dps(gyro_corrected);
            vec3f_t gyro_rads  = imu_gyro_dps_to_rads(gyro_dps);

            int64_t now_us = esp_timer_get_time();
            float dt = (now_us - last_us) / 1000000.0f;
            last_us = now_us;

            xSemaphoreTake(s_mutex, portMAX_DELAY);
            madgwick_update(&s_quaternion, gyro_rads, accel_g, dt);
            s_latest.quaternion             = s_quaternion;
            s_latest.euler                  = madgwick_to_euler(s_quaternion);
            s_latest.angular_velocity_rads  = gyro_rads;
            xSemaphoreGive(s_mutex);
        }
        else
        {
            ESP_LOGW(TAG, "IMU read failed: %s", esp_err_to_name(ret));
        }

        vTaskDelay(pdMS_TO_TICKS(ORIENTATION_TASK_PERIOD_MS));
    }
}

esp_err_t orientation_task_start(spi_device_handle_t imu,
                                  const imu_accel_calibration_t *accel_cal,
                                  const imu_gyro_calibration_t *gyro_cal)
{
    s_imu = imu;
    s_accel_cal = *accel_cal;
    s_gyro_cal = *gyro_cal;

    s_quaternion = (quaternion_t){ .w = 1.0f, .x = 0.0f, .y = 0.0f, .z = 0.0f };
    s_latest = (imu_telemetry_t){ .quaternion = s_quaternion };

    s_mutex = xSemaphoreCreateMutex();
    if (s_mutex == NULL)
    {
        ESP_LOGE(TAG, "Failed to create orientation mutex.");
        return ESP_ERR_NO_MEM;
    }

    BaseType_t ok = xTaskCreate(orientation_task_fn, "orientation_task",
                                 ORIENTATION_TASK_STACK_SIZE, NULL,
                                 ORIENTATION_TASK_PRIORITY, NULL);
    if (ok != pdPASS)
    {
        ESP_LOGE(TAG, "Failed to create orientation task.");
        return ESP_ERR_NO_MEM;
    }

    return ESP_OK;
}

void orientation_task_get_latest(imu_telemetry_t *out)
{
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    *out = s_latest;
    xSemaphoreGive(s_mutex);
}
