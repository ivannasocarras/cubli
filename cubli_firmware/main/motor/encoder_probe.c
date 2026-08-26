/*
Encoder probe: drives each wheel SLOWLY under firmware control, one at a time,
and prints raw pulse counts for all three. The Nidec FG output is open-collector
and only pulses while the motor is powered and turning, so back-driving by hand
is an unreliable stimulus - a commanded slow spin is the honest test. See
encoder_probe.h for how to read the result.

Only the axis under test is released (START high) and driven; the other two stay
braked, so exactly one wheel moves at a time. It still WILL spin a real wheel -
secure/clamp the motors before running.
*/

#include "encoder_probe.h"

#include "motor.h"
#include "pin.h"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "ENC_PROBE";

#define ENC_PROBE_TASK_STACK_SIZE   3072
#define ENC_PROBE_TASK_PRIORITY     5
#define ENC_PROBE_PERIOD_MS         250

// Effort applied to the wheel under test. The deadzone is ~20% (nothing turns
// below it - see motor_characterization.c), so this must clear it to prove
// anything. Raise it if a wheel doesn't move; lower it once counts are healthy.
#define ENC_PROBE_DRIVE_EFFORT_PCT  30
// How long to drive each axis before moving to the next, and how long to sit
// fully braked in between.
#define ENC_PROBE_DRIVE_MS          4000
#define ENC_PROBE_SETTLE_MS         1000

static const motor_pins_t s_motor_pins[3] = {
    { MOTOR_X_PWM_PIN, MOTOR_X_DIR_PIN, MOTOR_X_START_PIN, MOTOR_X_ENC_A_PIN, MOTOR_X_ENC_B_PIN, LEDC_CHANNEL_0 },
    { MOTOR_Y_PWM_PIN, MOTOR_Y_DIR_PIN, MOTOR_Y_START_PIN, MOTOR_Y_ENC_A_PIN, MOTOR_Y_ENC_B_PIN, LEDC_CHANNEL_1 },
    { MOTOR_Z_PWM_PIN, MOTOR_Z_DIR_PIN, MOTOR_Z_START_PIN, MOTOR_Z_ENC_A_PIN, MOTOR_Z_ENC_B_PIN, LEDC_CHANNEL_2 },
};

static const char s_axis_name[3] = { 'X', 'Y', 'Z' };

static motor_t s_motors[3];

// motor_set_speed() is inverted (0 = full, 255 = stopped); the rest of this
// file works in effort percent, same convention as motor_characterization.c.
static int duty_from_effort_pct(int effort_pct)
{
    if (effort_pct <= 0)   return 255;
    if (effort_pct > 100)  effort_pct = 100;
    return 255 - ((effort_pct * 255) / 100);
}

static void print_counts(void)
{
    ESP_LOGI(TAG, "counts   X=%6ld   Y=%6ld   Z=%6ld",
             (long)motor_get_pulses(&s_motors[0]),
             (long)motor_get_pulses(&s_motors[1]),
             (long)motor_get_pulses(&s_motors[2]));
}

// Drive one axis in one direction at ENC_PROBE_DRIVE_EFFORT_PCT for
// ENC_PROBE_DRIVE_MS, printing all three counts each period.
//
// The direction is latched from a FULL STOP: brake (START low), then set DIR,
// then release (START high). The Nidec driver appears to ignore a DIR change
// while it is running, so reversing on the fly does nothing - which is exactly
// why the characterization sweep (START raised once, DIR flipped mid-spin) never
// truly reverses. Stopping first is the honest test of whether DIR works at all.
//
// Counts are cleared after the restart so each direction shows a clean sign:
// CW should read one sign, CCW the other. If both read the same sign, the wheel
// is not physically reversing - DIR wire dead, or the driver still won't latch.
static void drive_axis_dir(int axis, bool clockwise)
{
    motor_stop(&s_motors[axis]);                       // brake + START low
    vTaskDelay(pdMS_TO_TICKS(ENC_PROBE_SETTLE_MS));    // let it actually stop

    motor_set_direction(&s_motors[axis], clockwise);   // set DIR while stopped
    motor_start(&s_motors[axis]);                      // release the brake
    motor_set_speed(&s_motors[axis], duty_from_effort_pct(ENC_PROBE_DRIVE_EFFORT_PCT));

    for (int i = 0; i < 3; i++)
    {
        motor_clear_pulses(&s_motors[i]);
    }

    ESP_LOGW(TAG, "axis %c  %s at %d%% - watch the sign:",
             s_axis_name[axis], clockwise ? "CW " : "CCW", ENC_PROBE_DRIVE_EFFORT_PCT);

    const int steps = ENC_PROBE_DRIVE_MS / ENC_PROBE_PERIOD_MS;
    for (int s = 0; s < steps; s++)
    {
        print_counts();
        vTaskDelay(pdMS_TO_TICKS(ENC_PROBE_PERIOD_MS));
    }

    motor_stop(&s_motors[axis]);   // brake before the next phase
}

static void encoder_probe_task_fn(void *arg)
{
    for (int i = 0; i < 3; i++)
    {
        motor_init(&s_motors[i], &s_motor_pins[i]);
    }

    // This mode exists to drive the wheels, so it takes the interlock.
    motor_set_armed(true);

    ESP_LOGW(TAG, "SECURE THE MOTORS - each wheel is driven in turn under power.");
    ESP_LOGW(TAG, "  pin map  X: A=%d B=%d   Y: A=%d B=%d   Z: A=%d B=%d",
             MOTOR_X_ENC_A_PIN, MOTOR_X_ENC_B_PIN,
             MOTOR_Y_ENC_A_PIN, MOTOR_Y_ENC_B_PIN,
             MOTOR_Z_ENC_A_PIN, MOTOR_Z_ENC_B_PIN);

    while (1)
    {
        for (int axis = 0; axis < 3; axis++)
        {
            // CW then CCW, each latched from a full stop. A working axis flips
            // the sign of its count between the two; a stuck DIR keeps it.
            drive_axis_dir(axis, true);
            drive_axis_dir(axis, false);
        }
    }
}

esp_err_t encoder_probe_task_start(void)
{
    BaseType_t ok = xTaskCreate(encoder_probe_task_fn, "enc_probe",
                                ENC_PROBE_TASK_STACK_SIZE, NULL,
                                ENC_PROBE_TASK_PRIORITY, NULL);
    if (ok != pdPASS)
    {
        ESP_LOGE(TAG, "Failed to create encoder probe task.");
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}
