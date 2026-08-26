/*
Motor characterization: drives one reaction wheel at a time through a
series of duty steps and logs raw encoder-derived wheel speed as CSV,
so the duty -> speed and duty -> torque relationships can be fitted
offline instead of guessed.

Each effort level is applied as a clean step from rest and then
released:

    drive   - step from stopped to the test duty, hold DRIVE_MS
    release - duty back to stopped, hold RELEASE_MS

Three things come out of one sweep:
  - the settled speed at the end of each drive phase gives the
    steady-state duty -> speed map (and the minimum duty that spins the
    wheel at all),
  - the spin-up slope at the start of each drive phase gives the
    accelerating torque, tau = Iw * dw/dt,
  - the release phase decays with no drive applied, which identifies
    bearing and driver drag on its own.

Speeds are published raw and unfiltered on purpose - all smoothing and
curve fitting happens offline, where the filter choice can be revisited
without reflashing.
*/

#include "motor_characterization.h"

#include <math.h>
#include <stdio.h>

#include "motor.h"
#include "pin.h"

#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "MOTOR_CHAR";

#define MOTOR_CHAR_TASK_STACK_SIZE      3072
#define MOTOR_CHAR_TASK_PRIORITY        5

// Sample period for the speed readout. Shorter resolves the spin-up
// transient better but quantizes worse: one encoder count is
// (1/200 rev) / dt, so at 10 ms a single count is ~3.1 rad/s. Drop to
// 5 ms if the spin-up looks under-sampled and the noise is tolerable.
#define MOTOR_CHAR_SAMPLE_PERIOD_MS     10

#define MOTOR_CHAR_DRIVE_MS             1500
#define MOTOR_CHAR_RELEASE_MS           1500

// Same encoder scaling as reaction_wheel_task.c: the Nidec 24H puts out
// 100 pulses per revolution per channel and motor_init()'s PCNT decode
// counts both edges of channel A, so one revolution = 200 counts.
#define MOTOR_CHAR_ENC_COUNTS_PER_REV   200.0f

// motor_set_speed() is inverted (0 = full speed, 255 = stopped). Only
// duty_from_effort_pct() knows that; everything else here works in
// "effort percent" where 0 = stopped and 100 = full.
#define MOTOR_CHAR_DUTY_STOPPED         255

// ---------------- Brake timing ----------------
// How fast the wheel can be STOPPED, which is what decides whether the
// jump-up manoeuvre (EDGE mode) is possible: the reaction impulse only lifts
// the cube if the wheel's momentum is dumped in far less time than the body
// takes to swing up (~0.28 s on current estimates - see
// cubli_LQR_controller/jumpup_feasibility.m).
//
// Two stop paths are measured because they are NOT the same mechanism and the
// sweep's ordinary release phase only exercises the first:
//   coast - duty to stopped, START still high: the driver ramps down
//   hard  - START pulled low: the driver's own emergency brake
//
// Sampling busy-waits rather than using vTaskDelay: CONFIG_FREERTOS_HZ is 100,
// so a tick is 10 ms and pdMS_TO_TICKS(2) would round to zero delay. The whole
// measurement blocks for at most MOTOR_CHAR_BRAKE_WATCH_MS, well inside the
// 5 s task watchdog.
#define MOTOR_CHAR_BRAKE_SPINUP_PCT     80
#define MOTOR_CHAR_BRAKE_SPINUP_MS      2000
#define MOTOR_CHAR_BRAKE_SAMPLE_US      2000
#define MOTOR_CHAR_BRAKE_WATCH_MS       600
// Consider the wheel stopped after this many consecutive empty sample
// windows. One count in a 2 ms window is ~15.7 rad/s, so that is the floor
// this can resolve - "stopped" really means "below ~16 rad/s".
#define MOTOR_CHAR_BRAKE_ZERO_WINDOWS   3

// Effort levels swept per direction. The low end is deliberately dense:
// balancing lives near zero command, so the deadzone (lowest effort that
// turns the wheel at all) and the minimum sustainable speed matter far more
// than the top of the range. If the wheel cannot turn slowly, it cannot make
// the small corrections balancing needs.
static const int s_effort_levels_pct[] = { 3, 5, 8, 12, 16, 20, 35, 50, 65, 80, 95 };
#define MOTOR_CHAR_NUM_LEVELS  (sizeof(s_effort_levels_pct) / sizeof(s_effort_levels_pct[0]))

// Bring-up axis selector: 0=X, 1=Y, 2=Z sweeps that motor alone; -1 sweeps all
// three in sequence. Restricting to the single wired axis during bring-up keeps
// an unconnected motor from padding the log with zero rows and a phantom brake
// test that looks like a failure.
#define MOTOR_CHAR_AXIS      (-1)
#define MOTOR_CHAR_NUM_AXES  (MOTOR_CHAR_AXIS >= 0 ? 1 : 3)

// Mirrors the pin/channel assignment in reaction_wheel_task.c. Reusing
// the same LEDC channels is intended: only one of the two tasks ever
// runs, so they never contend.
static const motor_pins_t s_motor_pins[3] = {
    {
        .pwm_pin = MOTOR_X_PWM_PIN,
        .dir_pin = MOTOR_X_DIR_PIN,
        .start_pin = MOTOR_X_START_PIN,
        .enc_a_pin = MOTOR_X_ENC_A_PIN,
        .enc_b_pin = MOTOR_X_ENC_B_PIN,
        .pwm_channel = LEDC_CHANNEL_0,
    },
    {
        .pwm_pin = MOTOR_Y_PWM_PIN,
        .dir_pin = MOTOR_Y_DIR_PIN,
        .start_pin = MOTOR_Y_START_PIN,
        .enc_a_pin = MOTOR_Y_ENC_A_PIN,
        .enc_b_pin = MOTOR_Y_ENC_B_PIN,
        .pwm_channel = LEDC_CHANNEL_1,
    },
    {
        .pwm_pin = MOTOR_Z_PWM_PIN,
        .dir_pin = MOTOR_Z_DIR_PIN,
        .start_pin = MOTOR_Z_START_PIN,
        .enc_a_pin = MOTOR_Z_ENC_A_PIN,
        .enc_b_pin = MOTOR_Z_ENC_B_PIN,
        .pwm_channel = LEDC_CHANNEL_2,
    },
};

static motor_t s_motors[3];

static int duty_from_effort_pct(int effort_pct)
{
    if (effort_pct <= 0)
    {
        return MOTOR_CHAR_DUTY_STOPPED;
    }
    if (effort_pct > 100)
    {
        effort_pct = 100;
    }
    return 255 - ((effort_pct * 255) / 100);
}

// Runs one drive-or-release phase, sampling wheel speed the whole way
// through and printing a CSV row per sample. effort_pct is logged for
// both phases (so a release row can be grouped with the drive step it
// followed) but only commanded when driving.
static void motor_characterization_run_phase(motor_t *motor,
                                             int      axis,
                                             bool     clockwise,
                                             int      effort_pct,
                                             bool     driving,
                                             uint32_t duration_ms)
{
    // Direction is NOT set here: the Nidec driver only latches DIR from a full
    // stop, so it is latched once per direction block in the task loop (with the
    // wheel braked) rather than mid-spin. clockwise is still passed for logging.
    if (driving)
    {
        motor_set_speed(motor, duty_from_effort_pct(effort_pct));
    }
    else
    {
        motor_set_speed(motor, MOTOR_CHAR_DUTY_STOPPED);
    }

    // Discard whatever accumulated while the command was being applied
    // so the first sample's window starts at the step itself.
    motor_clear_pulses(motor);

    const int64_t start_us = esp_timer_get_time();
    int64_t       last_us  = start_us;

    while ((esp_timer_get_time() - start_us) < ((int64_t)duration_ms * 1000))
    {
        vTaskDelay(pdMS_TO_TICKS(MOTOR_CHAR_SAMPLE_PERIOD_MS));

        const int64_t now_us = esp_timer_get_time();
        const float   dt_s   = (float)(now_us - last_us) / 1000000.0f;
        last_us = now_us;

        const int32_t counts = motor_get_pulses(motor);
        motor_clear_pulses(motor);

        // PCNT decodes quadrature, so counts are already signed by
        // direction of rotation - a negative omega here against a
        // clockwise command means the DIR line or the encoder channels
        // are wired backwards.
        const float omega_rad_s = (dt_s > 0.0f)
            ? ((float)counts / MOTOR_CHAR_ENC_COUNTS_PER_REV) * 2.0f * (float)M_PI / dt_s
            : 0.0f;

        printf("MCSV,%d,%d,%d,%s,%.3f,%ld,%.2f\n",
               axis,
               clockwise ? 1 : 0,
               effort_pct,
               driving ? "drive" : "release",
               (double)((float)(now_us - start_us) / 1000000.0f),
               (long)counts,
               (double)omega_rad_s);
    }
}

// Spin up, apply one of the two stop paths, and sample hard until the wheel
// stops - logging every window and printing the stop time.
static void motor_characterization_brake_test(motor_t *motor, int axis, bool hard)
{
    const char *phase = hard ? "brake_hard" : "brake_coast";

    // --- spin up and settle ---
    motor_start(motor);
    motor_set_direction(motor, true);
    motor_set_speed(motor, duty_from_effort_pct(MOTOR_CHAR_BRAKE_SPINUP_PCT));
    vTaskDelay(pdMS_TO_TICKS(MOTOR_CHAR_BRAKE_SPINUP_MS));

    // --- speed just before the brake, over a 50 ms window ---
    motor_clear_pulses(motor);
    vTaskDelay(pdMS_TO_TICKS(50));
    const int32_t pre_counts = motor_get_pulses(motor);
    const float   w0 = ((float)pre_counts / MOTOR_CHAR_ENC_COUNTS_PER_REV)
                       * 2.0f * (float)M_PI / 0.050f;

    // --- apply the stop, then sample as fast as we can resolve ---
    motor_clear_pulses(motor);
    const int64_t t0 = esp_timer_get_time();

    if (hard)
    {
        motor_stop(motor);              // START low: the driver's own brake
    }
    else
    {
        motor_set_speed(motor, 255);    // duty to stopped, START still high
    }

    int64_t last_us   = t0;
    int     zero_runs = 0;
    float   stop_s    = -1.0f;

    while ((esp_timer_get_time() - t0) < ((int64_t)MOTOR_CHAR_BRAKE_WATCH_MS * 1000))
    {
        esp_rom_delay_us(MOTOR_CHAR_BRAKE_SAMPLE_US);

        const int64_t now_us = esp_timer_get_time();
        const float   dt_s   = (float)(now_us - last_us) / 1000000.0f;
        last_us = now_us;

        const int32_t counts = motor_get_pulses(motor);
        motor_clear_pulses(motor);

        const float omega = (dt_s > 0.0f)
            ? ((float)counts / MOTOR_CHAR_ENC_COUNTS_PER_REV) * 2.0f * (float)M_PI / dt_s
            : 0.0f;

        printf("MCSV,%d,1,%d,%s,%.4f,%ld,%.2f\n",
               axis, MOTOR_CHAR_BRAKE_SPINUP_PCT, phase,
               (double)((float)(now_us - t0) / 1000000.0f),
               (long)counts, (double)omega);

        if (counts == 0)
        {
            if (++zero_runs >= MOTOR_CHAR_BRAKE_ZERO_WINDOWS && stop_s < 0.0f)
            {
                // Credit the stop to the first empty window, not the last.
                stop_s = (float)(now_us - t0) / 1000000.0f
                       - (float)((MOTOR_CHAR_BRAKE_ZERO_WINDOWS - 1)
                                 * MOTOR_CHAR_BRAKE_SAMPLE_US) / 1000000.0f;
                break;
            }
        }
        else
        {
            zero_runs = 0;
        }
    }

    motor_stop(motor);

    if (stop_s >= 0.0f)
    {
        ESP_LOGW(TAG, "axis %d %s: %.0f rad/s -> stopped in %.0f ms",
                 axis, phase, (double)w0, (double)(stop_s * 1000.0f));
    }
    else
    {
        ESP_LOGW(TAG, "axis %d %s: %.0f rad/s -> still turning after %d ms",
                 axis, phase, (double)w0, MOTOR_CHAR_BRAKE_WATCH_MS);
    }
}

static void motor_characterization_task_fn(void *arg)
{
    ESP_LOGI(TAG, "Starting sweep: %d axes x 2 directions x %d levels, ~%d s total.",
             MOTOR_CHAR_NUM_AXES, (int)MOTOR_CHAR_NUM_LEVELS,
             (int)((MOTOR_CHAR_NUM_AXES * 2 * MOTOR_CHAR_NUM_LEVELS *
                    (MOTOR_CHAR_DRIVE_MS + MOTOR_CHAR_RELEASE_MS)) / 1000));
    ESP_LOGI(TAG, "Keep clear of the wheels.");

    // Header shares the MCSV prefix so a single filter on the captured
    // console log yields a complete, parseable CSV file.
    printf("MCSV,axis,dir_cw,effort_pct,phase,t_s,counts,omega_rad_s\n");

    for (int axis = 0; axis < 3; axis++)
    {
        if (MOTOR_CHAR_AXIS >= 0 && axis != MOTOR_CHAR_AXIS) continue;

        for (int dir = 0; dir < 2; dir++)
        {
            const bool clockwise = (dir == 0);

            // Latch direction from a full stop. The Nidec driver ignores a DIR
            // change while running, so DIR must be set with the wheel braked and
            // START then re-raised - otherwise the wheel never reverses and the
            // CCW block just repeats the CW data. Only this wheel is released;
            // the other two stay braked so nothing else spins up.
            motor_stop(&s_motors[axis]);            // hard brake, START low
            vTaskDelay(pdMS_TO_TICKS(800));         // let it come to rest
            motor_set_direction(&s_motors[axis], clockwise);
            motor_start(&s_motors[axis]);           // release with DIR latched

            for (int i = 0; i < (int)MOTOR_CHAR_NUM_LEVELS; i++)
            {
                const int effort_pct = s_effort_levels_pct[i];

                ESP_LOGI(TAG, "axis %d  %s  effort %d%%",
                         axis, clockwise ? "CW" : "CCW", effort_pct);

                motor_characterization_run_phase(&s_motors[axis], axis, clockwise,
                                                 effort_pct, true,
                                                 MOTOR_CHAR_DRIVE_MS);
                motor_characterization_run_phase(&s_motors[axis], axis, clockwise,
                                                 effort_pct, false,
                                                 MOTOR_CHAR_RELEASE_MS);
            }
        }

        // Brake timing last: it needs the highest speeds of the whole run, so
        // everything gentler is already recorded if this trips anything.
        ESP_LOGI(TAG, "axis %d: brake timing (spins to %d%% - stay clear)",
                 axis, MOTOR_CHAR_BRAKE_SPINUP_PCT);
        motor_characterization_brake_test(&s_motors[axis], axis, false); // coast
        motor_characterization_brake_test(&s_motors[axis], axis, true);  // hard

        motor_stop(&s_motors[axis]);
    }

    ESP_LOGI(TAG, "Sweep complete - all motors stopped.");
    vTaskDelete(NULL);
}

esp_err_t motor_characterization_task_start(void)
{
    for (int axis = 0; axis < 3; axis++)
    {
        if (MOTOR_CHAR_AXIS >= 0 && axis != MOTOR_CHAR_AXIS) continue;
        motor_init(&s_motors[axis], &s_motor_pins[axis]);
    }

    // Motors boot disarmed; this sweep exists to drive them, so it takes the
    // interlock. The cube must already be clamped - see the header.
    motor_set_armed(true);

    BaseType_t ok = xTaskCreate(motor_characterization_task_fn, "motor_char",
                                MOTOR_CHAR_TASK_STACK_SIZE, NULL,
                                MOTOR_CHAR_TASK_PRIORITY, NULL);
    if (ok != pdPASS)
    {
        ESP_LOGE(TAG, "Failed to create motor characterization task.");
        return ESP_ERR_NO_MEM;
    }

    return ESP_OK;
}












// & $py "$env:IDF_PATH\tools\idf.py" -p COM4 flash
// & $py "$env:IDF_PATH\tools\idf.py" -p COM4 monitor | Tee-Object -FilePath motor_char.log