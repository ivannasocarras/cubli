#include <math.h>

#include "esp_log.h"
#include "esp_err.h"
#include "nvs_flash.h"
#include "driver/spi_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "pin.h"
#include "ble_manager.h"
#include "wifi_manager.h"
#include "ws_telemetry_server.h"
#include "imu/icm20948.h"
#include "imu/imu_calibration.h"
#include "imu/imu_calibration_storage.h"
#include "imu/orientation_task.h"
#include "reaction_wheel_task.h"

static const char *TAG = "CUBLI_MAIN";

static void init_nvs(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
}

static void init_imu_spi_bus(void)
{
    spi_bus_config_t bus_cfg = {
        .mosi_io_num     = SPI_MOSI_GPIO,
        .miso_io_num     = SPI_MISO_GPIO,
        .sclk_io_num     = SPI_SCLK_GPIO,
        .quadwp_io_num   = -1,
        .quadhd_io_num   = -1,
        .max_transfer_sz = 32,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &bus_cfg, SPI_DMA_CH_AUTO));
}

// Loads accel calibration from flash, or runs the interactive
// 6-position calibration (and saves the result) if none is stored yet.
static void get_accel_calibration(spi_device_handle_t imu, imu_accel_calibration_t *cal)
{
    if (imu_accel_calibration_load(cal) == ESP_OK)
    {
        ESP_LOGI(TAG, "Using saved accel calibration: scale=(%.6f, %.6f, %.6f) bias=(%.3f, %.3f, %.3f)",
                 cal->scale.x, cal->scale.y, cal->scale.z,
                 cal->bias.x, cal->bias.y, cal->bias.z);
        return;
    }

    ESP_LOGW(TAG, "No saved accel calibration found - running 6-position calibration.");

    while (imu_calibrate_accelerometer(imu, cal) != ESP_OK)
    {
        ESP_LOGE(TAG, "Accel calibration failed - retrying.");
    }

    imu_accel_calibration_save(cal);
}

// Gyro bias isn't persisted (it drifts with temperature more than the
// accel scale/bias does), so it's just re-measured on every boot. The
// IMU must be held still for this - see imu_calibrate_gyro().
static void get_gyro_calibration(spi_device_handle_t imu, imu_gyro_calibration_t *cal)
{
    while (imu_calibrate_gyro(imu, cal) != ESP_OK)
    {
        ESP_LOGE(TAG, "Gyro calibration failed - retrying.");
    }
}

void app_main(void)
{
    init_nvs();
    init_imu_spi_bus();

    spi_device_handle_t imu;
    ESP_ERROR_CHECK(icm20948_init(&imu));

    imu_accel_calibration_t accel_cal;
    get_accel_calibration(imu, &accel_cal);

    imu_gyro_calibration_t gyro_cal;
    get_gyro_calibration(imu, &gyro_cal);

    // Orientation fusion and reaction wheel control only need the
    // IMU, so they start first and unconditionally - see
    // orientation_task.c and reaction_wheel_task.c. Reaction wheel
    // control reads orientation_task's published state every cycle,
    // so it must start after orientation_task_start().
    ESP_ERROR_CHECK(orientation_task_start(imu, &accel_cal, &gyro_cal));
    ESP_ERROR_CHECK(reaction_wheel_task_start());

    // BLE is brought up last and is best-effort: a radio/stack
    // failure here is logged, not ESP_ERROR_CHECK'd, so it can never
    // take down orientation or motor control. The board balances
    // fine with no phone ever connected - BLE only adds telemetry
    // streaming and, in the future, remote control on top.
    esp_err_t ble_ret = ble_manager_init();
    if (ble_ret != ESP_OK)
    {
        ESP_LOGE(TAG, "BLE init failed (%s) - continuing without Bluetooth telemetry.", esp_err_to_name(ble_ret));
    }

    // WiFi + WebSocket telemetry mirrors BLE: best-effort, never
    // allowed to take down balancing. It exists so the app can stream
    // telemetry inside Expo Go, which has no Bluetooth support. The
    // server starts even before WiFi associates - it just has no
    // clients until the network is up.
    esp_err_t wifi_ret = wifi_manager_init();
    if (wifi_ret != ESP_OK)
    {
        ESP_LOGW(TAG, "WiFi init failed (%s) - continuing without WiFi telemetry.", esp_err_to_name(wifi_ret));
    }
    else
    {
        esp_err_t ws_ret = ws_telemetry_server_start();
        if (ws_ret != ESP_OK)
        {
            ESP_LOGE(TAG, "WebSocket server failed (%s) - continuing without WiFi telemetry.", esp_err_to_name(ws_ret));
        }
    }

    // Nothing else in the pipeline logs anything periodically - both
    // orientation_task and reaction_wheel_task update their state
    // silently in the background. Without this, the monitor goes
    // quiet after boot with no way to tell the board is still alive
    // or to see what the IMU is actually reporting.
    while (1)
    {
        imu_telemetry_t telemetry;
        orientation_task_get_latest(&telemetry);
        ESP_LOGI(TAG, "Orientation (deg): roll=%.1f pitch=%.1f yaw=%.1f",
                 telemetry.euler.roll * (180.0f / (float)M_PI),
                 telemetry.euler.pitch * (180.0f / (float)M_PI),
                 telemetry.euler.yaw * (180.0f / (float)M_PI));
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
