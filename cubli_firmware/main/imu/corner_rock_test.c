/*
Corner rock test: capture the vertex balance reference, then stream the
two-axis tilt state alongside the raw gyro for tools/fit_corner_rock.py. See
corner_rock_test.h for the why and the procedure.

Touches no motors and owns no pins - safe on the assembled cube.
*/

#include "corner_rock_test.h"

#include <math.h>
#include <stdio.h>

#include "corner_tilt.h"
#include "orientation_task.h"
#include "balance_storage.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "CORNER_ROCK";

#define CORNER_ROCK_STACK_SIZE   4096
#define CORNER_ROCK_PRIORITY     5          // same as orientation_task: a reader

// 50 Hz, as rock_test.c: ~10x the hand-rocking frequency and within what the
// 115200-baud console sustains. The fit differentiates the logged angle, so
// resolving ~1 Hz motion cleanly is what matters.
#define CORNER_ROCK_PERIOD_MS    20
#define CORNER_ROCK_HZ           (1000 / CORNER_ROCK_PERIOD_MS)

// Set to 1 to ignore the stored reference and capture a new one (after
// moving hardware, or to balance on a different corner). Ship at 0.
#define CORNER_ROCK_FORCE_RECAPTURE  0

// Wait this long AFTER orientation_task reports acquired before capturing.
// Madgwick's correction step is normalized, so at the acquisition gain the
// estimate hops around the true attitude by ~beta*dt = 0.14 deg; captured at
// the handover, that hop becomes a permanent offset in the reference. At the
// flight gain it settles in well under a second - the host test
// (tools/test_corner_tilt.c) measured 0.19 deg of error without this wait and
// 0.02 deg with it.
#define CORNER_ROCK_SETTLE_MS    2000

// The data stream scrolls at 50 lines a second, which buries any prompt
// printed during it. So the test runs for a fixed time and then STOPS, and
// the "done" banner is the first thing on screen once the scrolling ends -
// no reading is needed while it runs.
#define CORNER_ROCK_STREAM_S     60
#define CORNER_ROCK_COUNTDOWN_S  3

// Capture gates, the same three the edge capture needed (balance_task.c):
//   still  - magnitude of the low-passed gyro VECTOR, over all axes (on a
//            corner every axis can move the reference). Filter first, THEN
//            take the magnitude: the magnitude of noise is always positive,
//            so low-passing |gyro| converges to the noise floor, not to zero.
//            The first version did exactly that and read 0.04-0.06 rad/s
//            against a 0.05 limit while the up-vector held within 0.02 deg -
//            the capture could never complete (2026-09-21, three logs).
//   span   - the up-vector must not drift across the window: a rate gate
//            alone cannot see a slow slide.
//   corner - the pose must actually be a corner (corner_tilt_is_corner_pose),
//            so a cube lying on its face or edge is never stored.
#define CORNER_CAPTURE_STILL_RAD_S   0.05f
#define CORNER_CAPTURE_STILL_ALPHA   0.2f       // ~0.1 s settle at 50 Hz
#define CORNER_CAPTURE_SPAN_RAD      0.017f     // ~1 deg across the window
#define CORNER_CAPTURE_CYCLES        CORNER_ROCK_HZ   // ~1 s held still

static float vdot(vec3f_t a, vec3f_t b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

static void banner(const char *line1, const char *line2)
{
    printf("\n\n"
           "############################################################\n"
           "##  %s\n"
           "##  %s\n"
           "############################################################\n\n",
           line1, line2);
}

static vec3f_t vnorm(vec3f_t a)
{
    const float n = sqrtf(vdot(a, a));
    return (n > 1e-9f) ? (vec3f_t){ a.x / n, a.y / n, a.z / n } : a;
}

// Blocks until the cube has been held still on a corner for a second, then
// returns the averaged up-vector.
static vec3f_t corner_capture(void)
{
    banner("CAPTURE: stand the cube on its CORNER,",
           "hold it balanced and STILL until you see 'CAPTURED'.");

    vec3f_t sum = { 0 };
    vec3f_t first = { 0 };
    vec3f_t g_lp  = { 1.0f, 0.0f, 0.0f };   // starts "moving" until it settles
    int     count = 0;
    int64_t last_log_us = 0;

    TickType_t next_wake = xTaskGetTickCount();
    while (1)
    {
        vTaskDelayUntil(&next_wake, pdMS_TO_TICKS(CORNER_ROCK_PERIOD_MS));

        imu_telemetry_t imu;
        orientation_task_get_latest(&imu);
        const vec3f_t up = vnorm(corner_tilt_up_from_quat(imu.quaternion));
        const vec3f_t g  = imu.angular_velocity_rads;

        g_lp.x += CORNER_CAPTURE_STILL_ALPHA * (g.x - g_lp.x);
        g_lp.y += CORNER_CAPTURE_STILL_ALPHA * (g.y - g_lp.y);
        g_lp.z += CORNER_CAPTURE_STILL_ALPHA * (g.z - g_lp.z);
        const float still = sqrtf(vdot(g_lp, g_lp));

        if (count == 0)
        {
            first = up;
        }
        const float span = acosf(fminf(1.0f, vdot(up, first)));
        const bool  corner = corner_tilt_is_corner_pose(up);

        if (still < CORNER_CAPTURE_STILL_RAD_S &&
            span < CORNER_CAPTURE_SPAN_RAD &&
            corner)
        {
            sum.x += up.x; sum.y += up.y; sum.z += up.z;
            count++;
        }
        else
        {
            sum = (vec3f_t){ 0 };
            count = 0;
        }

        const int64_t now_us = esp_timer_get_time();
        if (now_us - last_log_us > 500000)
        {
            last_log_us = now_us;
            ESP_LOGI(TAG, "CAPTURE  up=(%+.3f %+.3f %+.3f)%s  rate=%.3f  "
                          "span=%.2f deg  still %d/%d",
                     (double)up.x, (double)up.y, (double)up.z,
                     corner ? "" : " NOT ON A CORNER",
                     (double)still, (double)(span * 180.0f / (float)M_PI),
                     count, CORNER_CAPTURE_CYCLES);
        }

        if (count >= CORNER_CAPTURE_CYCLES)
        {
            return vnorm(sum);
        }
    }
}

static void corner_rock_task_fn(void *arg)
{
    while (!orientation_task_is_acquired())
    {
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    vTaskDelay(pdMS_TO_TICKS(CORNER_ROCK_SETTLE_MS));

    vec3f_t up_ref;
    corner_tilt_frame_t frame;
    bool have_ref = false;

#if !CORNER_ROCK_FORCE_RECAPTURE
    if (balance_corner_ref_load(&up_ref) == ESP_OK)
    {
        have_ref = corner_tilt_frame_build(up_ref, &frame);
        if (!have_ref)
        {
            ESP_LOGE(TAG, "Stored corner reference is not a corner pose - "
                          "recapturing.");
        }
    }
#endif

    while (!have_ref)
    {
        up_ref = corner_capture();
        have_ref = corner_tilt_frame_build(up_ref, &frame);
        if (have_ref)
        {
            balance_corner_ref_save(up_ref);
        }
    }

    ESP_LOGW(TAG, "Reference up = (%+.4f %+.4f %+.4f)",
             (double)frame.zp.x, (double)frame.zp.y, (double)frame.zp.z);
    ESP_LOGW(TAG, "  xp = (%+.4f %+.4f %+.4f)   yp = (%+.4f %+.4f %+.4f)",
             (double)frame.xp.x, (double)frame.xp.y, (double)frame.xp.z,
             (double)frame.yp.x, (double)frame.yp.y, (double)frame.yp.z);
    ESP_LOGW(TAG, "  wheel signs X/Y/Z = %+.0f %+.0f %+.0f  (the corner in use)",
             (double)frame.wheel_sign[0], (double)frame.wheel_sign[1],
             (double)frame.wheel_sign[2]);
    banner("CAPTURED. Keep it on this corner.",
           "Start ROCKING when the countdown ends: several directions.");
    for (int s = CORNER_ROCK_COUNTDOWN_S; s > 0; s--)
    {
        printf("   ... %d\n", s);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    printf("   ROCK NOW - it stops by itself after %d s.\n\n", CORNER_ROCK_STREAM_S);

    printf("KCSV,t_s,theta1,theta2,rate1,rate2,tilt,gx,gy,gz,upx,upy,upz\n");

    const int64_t start_us = esp_timer_get_time();
    const int64_t end_us   = start_us + (int64_t)CORNER_ROCK_STREAM_S * 1000000;
    TickType_t next_wake = xTaskGetTickCount();

    while (esp_timer_get_time() < end_us)
    {
        vTaskDelayUntil(&next_wake, pdMS_TO_TICKS(CORNER_ROCK_PERIOD_MS));

        imu_telemetry_t imu;
        orientation_task_get_latest(&imu);
        const vec3f_t up = corner_tilt_up_from_quat(imu.quaternion);
        const vec3f_t g  = imu.angular_velocity_rads;
        const corner_tilt_t t = corner_tilt_compute(&frame, up, g);

        const int64_t now_us = esp_timer_get_time();
        printf("KCSV,%.3f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.4f,%.4f,%.4f\n",
               (double)((float)(now_us - start_us) / 1000000.0f),
               (double)t.theta[0], (double)t.theta[1],
               (double)t.theta_dot[0], (double)t.theta_dot[1],
               (double)t.tilt_rad,
               (double)g.x, (double)g.y, (double)g.z,
               (double)up.x, (double)up.y, (double)up.z);
    }

    // Repeat the banner so it is on screen whenever the operator looks.
    while (1)
    {
        banner("DONE - stop logging now (Ctrl+T, then Ctrl+L),",
               "then run:  python tools/fit_corner_rock.py <log>");
        vTaskDelay(pdMS_TO_TICKS(10000));
    }
}

esp_err_t corner_rock_test_task_start(void)
{
    BaseType_t ok = xTaskCreate(corner_rock_task_fn, "corner_rock",
                                CORNER_ROCK_STACK_SIZE, NULL,
                                CORNER_ROCK_PRIORITY, NULL);
    if (ok != pdPASS)
    {
        ESP_LOGE(TAG, "Failed to create corner rock test task.");
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}
