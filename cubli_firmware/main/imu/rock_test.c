/*
Rock-test streamer: fused Euler angles and raw gyro rates, one CSV line per
sample, so tools/fit_rock_test.py can regress each gyro axis against the
derivative of each Euler angle and identify the balance-axis rate channel by
slope. See rock_test.h for the why and the procedure.

Touches no motors and owns no pins - safe on the assembled cube.
*/

#include "rock_test.h"

#include <math.h>
#include <stdio.h>

#include "orientation_task.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "ROCK_TEST";

#define ROCK_TEST_STACK_SIZE   4096
#define ROCK_TEST_PRIORITY     5        // same as orientation_task: just a reader

// 50 Hz: ~10x the hand-rocking frequency, and ~3 KB/s of CSV - comfortably
// inside what the 115200-baud console sustains alongside the periodic logs.
// The fit differentiates the LOGGED angle, so what matters is resolving the
// ~1 Hz motion cleanly, not matching the 200 Hz fusion rate.
#define ROCK_TEST_PERIOD_MS    20

static void rock_test_task_fn(void *arg)
{
    const int64_t start_us = esp_timer_get_time();
    int64_t last_hint_us = 0;

    printf("RCSV,t_s,roll,pitch,yaw,gx,gy,gz\n");

    TickType_t next_wake = xTaskGetTickCount();
    const TickType_t period_ticks = pdMS_TO_TICKS(ROCK_TEST_PERIOD_MS);

    while (1)
    {
        vTaskDelayUntil(&next_wake, period_ticks);

        imu_telemetry_t imu;
        orientation_task_get_latest(&imu);

        const int64_t now_us = esp_timer_get_time();

        printf("RCSV,%.3f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f\n",
               (double)((float)(now_us - start_us) / 1000000.0f),
               (double)imu.euler.roll,
               (double)imu.euler.pitch,
               (double)imu.euler.yaw,
               (double)imu.angular_velocity_rads.x,
               (double)imu.angular_velocity_rads.y,
               (double)imu.angular_velocity_rads.z);

        if ((now_us - last_hint_us) > 10000000)
        {
            last_hint_us = now_us;
            ESP_LOGI(TAG, "Stand the cube on its BALANCE EDGE and rock it "
                          "gently (~1 Hz, a few deg) about that edge for ~30 s, "
                          "then fit with tools/fit_rock_test.py.");
        }
    }
}

esp_err_t rock_test_task_start(void)
{
    BaseType_t ok = xTaskCreate(rock_test_task_fn, "rock_test",
                                ROCK_TEST_STACK_SIZE, NULL,
                                ROCK_TEST_PRIORITY, NULL);
    if (ok != pdPASS)
    {
        ESP_LOGE(TAG, "Failed to create rock test task.");
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}
