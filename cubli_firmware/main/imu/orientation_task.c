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

#include <math.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

static const char *TAG = "ORIENTATION_TASK";

static spi_device_handle_t     s_imu;
static imu_accel_calibration_t s_accel_cal;
static imu_gyro_calibration_t  s_gyro_cal;

// ---------------- Live gyro-bias tracker ----------------
// The boot calibration measures gyro bias once, over 2 s, and then it is fixed
// for the session - but bias walks with temperature, and the board warms up.
// Residual bias integrates straight into the orientation estimate.
//
// MADGWICK_BETA normally mops that up using the accelerometer. During
// balancing it cannot: the accel reads the cube's own acceleration as well as
// gravity, which is exactly why beta had to be cut from 0.1 to 0.005. So the
// gyro is now trusted for long stretches with nothing correcting its zero.
//
// The fix is to measure the zero when the accelerometer IS trustworthy. A
// stationary cube has gyro = 0 by definition and |accel| = 1 g; anything the
// gyro reads then is bias. Track it while stationary, subtract it always.
// Being stationary is confirmed on BOTH sensors so that a slow, steady
// rotation - which looks quiet on the gyro alone - cannot be mistaken for
// stillness and poison the estimate.
// Threshold on a LOW-PASSED gyro magnitude, not an instantaneous one. Two
// reasons, both measured on a stationary cube:
//
//   * Per-sample noise runs 0.04-0.07 rad/s. Testing the instantaneous value
//     and demanding 100 CONSECUTIVE passes is unreachable - one noisy sample
//     per half second resets the count, and the tracker sat at 0/100 forever.
//     This is the third gate in this project to fail exactly that way (see
//     also the CAPTURE stillness gate and swing_step's settle gate): an
//     instantaneous threshold plus a consecutive-run requirement does not
//     survive contact with sensor noise. Filter first, then test.
//
//   * |gx|+|gy|+|gz| has a POSITIVE mean even at zero bias, because
//     E[|noise|] > 0. The sum floors out around 0.05 however still the cube
//     is, so a threshold below that can never be met by anything.
//
// 0.12 rad/s = 6.9 deg/s of sustained rotation sits comfortably above that
// noise floor while still rejecting any real movement.
#define BIAS_STILL_GYRO_RAD_S   0.12f   // on the FILTERED magnitude
#define BIAS_MAG_ALPHA          0.02f   // ~2.5 s settle on the magnitude
#define BIAS_STILL_ACCEL_G      0.05f   // |accel| within this of 1 g
#define BIAS_SETTLE_CYCLES      100     // ~0.5 s of stillness before trusting it
#define BIAS_ALPHA              0.001f  // ~5 s time constant at 200 Hz

// TRIED AND REVERTED 2026-08-25. Subtracting this estimate made things worse,
// not better: median filter drift across balance runs went 0.173 -> 0.538
// deg/s and mean hold time fell from 6.2 s to 5.4 s.
//
// Why it backfired: the estimate wanders by ~0.001 rad/s between updates,
// which is the same size as the bias it is trying to remove. Subtracting a
// noisy estimate of a small quantity injects more error than it takes out.
// Madgwick's beta already corrects slow gyro drift using the accelerometer,
// and doing it a second way with a worse estimator just fights it.
//
// Left in, disabled, because the measurement itself was informative: the
// residual bias after boot calibration really is about -0.157 deg/s on z,
// roughly 3x what the swing logs suggested.
#define BIAS_TRACKER_ENABLED    0

static vec3f_t s_gyro_bias_live;

static SemaphoreHandle_t s_mutex;
static quaternion_t      s_quaternion;    // Madgwick's running state
static imu_telemetry_t   s_latest;        // published each loop

// Single word written once by this task, read by anyone - no lock needed.
static volatile bool     s_acquired;

static void orientation_task_fn(void *arg)
{
    int64_t last_us = esp_timer_get_time();
    const int64_t start_us = last_us;
    int64_t last_bias_log_us = last_us;
    int     still_cycles = 0;
    float   gyro_mag_lp  = 0.0f;
    bool acquired = false;

    while (1)
    {
        // Beta schedule. The quaternion starts at identity, so the filter has
        // to find the true attitude before anything downstream is meaningful.
        // Acquire at a high gain, then hand over to the flight gain, which is
        // deliberately low because a balancing cube's accelerometer reads its
        // own acceleration as well as gravity - see madgwick.h.
        if (!acquired && (esp_timer_get_time() - start_us) > MADGWICK_ACQUIRE_MS * 1000)
        {
            madgwick_set_beta(MADGWICK_BETA);
            acquired = true;
            s_acquired = true;
            ESP_LOGI(TAG, "Orientation acquired - beta %.3f -> %.3f (trusting the gyro).",
                     (double)MADGWICK_BETA_ACQUIRE, (double)MADGWICK_BETA);
        }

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

            // Update the live bias estimate only while genuinely stationary.
            gyro_mag_lp += BIAS_MAG_ALPHA *
                           ((fabsf(gyro_rads.x) + fabsf(gyro_rads.y) +
                             fabsf(gyro_rads.z)) - gyro_mag_lp);
            const float accel_mag = sqrtf(accel_g.x * accel_g.x +
                                          accel_g.y * accel_g.y +
                                          accel_g.z * accel_g.z);
            if (gyro_mag_lp < BIAS_STILL_GYRO_RAD_S &&
                fabsf(accel_mag - 1.0f) < BIAS_STILL_ACCEL_G)
            {
                if (++still_cycles > BIAS_SETTLE_CYCLES)
                {
                    s_gyro_bias_live.x += BIAS_ALPHA * (gyro_rads.x - s_gyro_bias_live.x);
                    s_gyro_bias_live.y += BIAS_ALPHA * (gyro_rads.y - s_gyro_bias_live.y);
                    s_gyro_bias_live.z += BIAS_ALPHA * (gyro_rads.z - s_gyro_bias_live.z);
                }
            }
            else
            {
                still_cycles = 0;
            }

            // Subtract it everywhere: the filter sees an unbiased gyro, and so
            // does balance_task, which takes theta_dot from the published rate.
#if BIAS_TRACKER_ENABLED
            const vec3f_t gyro_unbiased = {
                gyro_rads.x - s_gyro_bias_live.x,
                gyro_rads.y - s_gyro_bias_live.y,
                gyro_rads.z - s_gyro_bias_live.z,
            };
#else
            const vec3f_t gyro_unbiased = gyro_rads;
#endif

            if ((now_us - last_bias_log_us) > 10000000)
            {
                last_bias_log_us = now_us;
                ESP_LOGI(TAG, "gyro bias %.4f %.4f %.4f rad/s (%.3f deg/s on z) "
                              "| gate: gyro %.4f/%.2f accel %.3f/1.00 still %d/%d",
                         (double)s_gyro_bias_live.x, (double)s_gyro_bias_live.y,
                         (double)s_gyro_bias_live.z,
                         (double)(s_gyro_bias_live.z * 57.2958f),
                         (double)gyro_mag_lp, (double)BIAS_STILL_GYRO_RAD_S,
                         (double)accel_mag, still_cycles, BIAS_SETTLE_CYCLES);
            }

            xSemaphoreTake(s_mutex, portMAX_DELAY);
            madgwick_update(&s_quaternion, gyro_unbiased, accel_g, dt);
            s_latest.quaternion             = s_quaternion;
            s_latest.euler                  = madgwick_to_euler(s_quaternion);
            s_latest.angular_velocity_rads  = gyro_unbiased;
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

bool orientation_task_is_acquired(void)
{
    return s_acquired;
}
