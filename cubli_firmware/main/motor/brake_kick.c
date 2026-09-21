/*
Brake-kick measurement: spin wheel X to a target speed, engage the Nidec's
hard brake, and log wheel speed + tilt rate + tilt through the momentum dump.
See brake_kick.h for why and for the procedure.

Runs ONCE per boot and disarms itself afterwards - a test that repeats on its
own next to a just-kicked cube is a test that eventually kicks a hand.
*/

#include "brake_kick.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "motor.h"
#include "pin.h"
#include "balance_control.h"       // effort<->speed map constants
#include "imu/orientation_task.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "BRAKE_KICK";

#define BRAKE_KICK_STACK_SIZE     4096
#define BRAKE_KICK_PRIORITY       6
#define BRAKE_KICK_PERIOD_MS      5       // 200 Hz, same clock as balancing

#define BRAKE_KICK_OMEGA_RAD_S    317.0f  // spin to the measured ceiling
#define BRAKE_KICK_DIR_CW         1       // flip if pitch kicks negative
#define BRAKE_KICK_SPIN_TOL_RAD_S 20.0f
#define BRAKE_KICK_SPIN_TIMEOUT_S 8
#define BRAKE_KICK_HOLD_CYCLES    200     // 1 s steady before the dump
#define BRAKE_KICK_LOG_S          2.5f    // post-brake logging window
#define BRAKE_KICK_COUNTDOWN_S    5

// Same convention as balance_task: encoder negated so + omega = + command.
#define BRAKE_KICK_ENC_CPR        200.0f

typedef enum { PH_SPINUP = 0, PH_HOLD = 1, PH_BRAKE = 2, PH_DONE = 3 } phase_t;

static const motor_pins_t s_motor_x_pins = {
    .pwm_pin = MOTOR_X_PWM_PIN,
    .dir_pin = MOTOR_X_DIR_PIN,
    .start_pin = MOTOR_X_START_PIN,
    .enc_a_pin = MOTOR_X_ENC_A_PIN,
    .enc_b_pin = MOTOR_X_ENC_B_PIN,
    .pwm_channel = LEDC_CHANNEL_0,
};

static motor_t s_motor;

static float measure_omega(float dt_s, float prev)
{
    int32_t delta = motor_get_pulses(&s_motor);
    motor_clear_pulses(&s_motor);
    if (dt_s <= 0.0f) return prev;
    float raw = -((float)delta / BRAKE_KICK_ENC_CPR) * 2.0f * (float)M_PI / dt_s;
    // Light smoothing only: the brake ramp is the measurement, and a heavy
    // filter would smear the very slope this exists to capture.
    return prev + 0.5f * (raw - prev);
}

static void brake_kick_task_fn(void *arg)
{
    // The fused pitch sweeps through garbage while the filter acquires;
    // spinning a wheel next to that would time the kick against noise.
    while (!orientation_task_is_acquired())
    {
        vTaskDelay(pdMS_TO_TICKS(200));
    }

    for (int s = BRAKE_KICK_COUNTDOWN_S; s > 0; s--)
    {
        ESP_LOGW(TAG, "Brake kick in %d - cube FLAT ON THE FLOOR, hands and "
                      "everything else CLEAR.", s);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }

    motor_init(&s_motor, &s_motor_x_pins);
    motor_set_armed(true);
    motor_set_direction(&s_motor, BRAKE_KICK_DIR_CW ? true : false);
    motor_clear_pulses(&s_motor);
    motor_start(&s_motor);

    float effort = (BRAKE_KICK_OMEGA_RAD_S - BALANCE_SPD_MAP_INTERCEPT)
                   / BALANCE_SPD_MAP_SLOPE;
    if (effort > 100.0f) effort = 100.0f;
    motor_set_speed(&s_motor, 255 - (int)((effort * 255.0f) / 100.0f));

    printf("KCSV,t_s,phase,omega,gy,pitch\n");

    phase_t phase = PH_SPINUP;
    float   omega = 0.0f;
    int     hold_count = 0;
    int64_t start_us = esp_timer_get_time();
    int64_t last_us = start_us;
    int64_t brake_us = 0;
    int     log_div = 0;

    TickType_t next_wake = xTaskGetTickCount();
    const TickType_t period_ticks = pdMS_TO_TICKS(BRAKE_KICK_PERIOD_MS);

    while (1)
    {
        vTaskDelayUntil(&next_wake, period_ticks);

        int64_t now_us = esp_timer_get_time();
        float   dt_s   = (float)(now_us - last_us) / 1000000.0f;
        last_us = now_us;
        float   t_s    = (float)(now_us - start_us) / 1000000.0f;

        omega = measure_omega(dt_s, omega);

        imu_telemetry_t imu;
        orientation_task_get_latest(&imu);

        switch (phase)
        {
        case PH_SPINUP:
            if (fabsf(omega - BRAKE_KICK_OMEGA_RAD_S) < BRAKE_KICK_SPIN_TOL_RAD_S)
            {
                phase = PH_HOLD;
                hold_count = 0;
                ESP_LOGW(TAG, "At speed (%.0f rad/s) - braking in 1 s.",
                         (double)omega);
            }
            else if (t_s > (float)BRAKE_KICK_SPIN_TIMEOUT_S)
            {
                motor_stop(&s_motor);
                motor_set_armed(false);
                phase = PH_DONE;
                ESP_LOGE(TAG, "Never reached target speed (at %.0f rad/s) - "
                              "disarmed. Battery low, or wheel obstructed?",
                         (double)omega);
            }
            break;

        case PH_HOLD:
            if (++hold_count >= BRAKE_KICK_HOLD_CYCLES)
            {
                motor_stop(&s_motor);      // the experiment: hard brake
                brake_us = now_us;
                phase = PH_BRAKE;
                ESP_LOGW(TAG, "BRAKE at t=%.3f s, omega=%.0f rad/s.",
                         (double)t_s, (double)omega);
            }
            break;

        case PH_BRAKE:
            if ((float)(now_us - brake_us) / 1000000.0f > BRAKE_KICK_LOG_S)
            {
                motor_set_armed(false);    // belt over the already-set brake
                phase = PH_DONE;
                ESP_LOGW(TAG, "Done - one shot per boot. Reset to repeat, "
                              "then fit with tools/fit_brake_kick.py.");
            }
            break;

        case PH_DONE:
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        // 200 Hz through the dump - the brake ramp lasts a few tens of ms
        // and IS the measurement. 20 Hz everywhere else.
        bool full_rate = (phase == PH_BRAKE);
        if (full_rate || ++log_div >= 10)
        {
            log_div = 0;
            printf("KCSV,%.3f,%d,%.1f,%.4f,%.4f\n",
                   (double)t_s, (int)phase, (double)omega,
                   (double)imu.angular_velocity_rads.y,
                   (double)imu.euler.pitch);
        }
    }
}

esp_err_t brake_kick_task_start(void)
{
    BaseType_t ok = xTaskCreate(brake_kick_task_fn, "brake_kick",
                                BRAKE_KICK_STACK_SIZE, NULL,
                                BRAKE_KICK_PRIORITY, NULL);
    if (ok != pdPASS)
    {
        ESP_LOGE(TAG, "Failed to create brake kick task.");
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}
