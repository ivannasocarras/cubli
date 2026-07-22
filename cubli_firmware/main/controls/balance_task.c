/*
Single-axis edge balancing: runs the discrete LQR from
cubli_LQR_controller/edge_balance_model.m at 200 Hz on one reaction wheel.

State fed to the gain is x = [theta, theta_dot, wheel_omega]:
    theta       tilt error from the BALANCE POINT (not from euler zero -
                the cube stands on an edge, so upright is a nonzero
                Euler reading, captured on first boot and kept in NVS;
                see balance_storage.h)
    theta_dot   tilt rate, straight off the gyro
    wheel_omega measured wheel speed, from the encoder

The controller output u = -K*x is a commanded wheel SPEED in rad/s, which
is converted to duty through the effort->speed line measured by
motor_characterization. Regulating wheel speed toward zero is part of the
control objective, not an afterthought: without the third gain term the
wheel winds up until it saturates and the cube falls.

Safety model: start braked (in CAPTURE on first boot, otherwise IDLE), only
engage once the cube is held near the balance point, and latch into FAULT
(wheel braked) on any trip. FAULT is sticky until reset - a controller that
re-arms itself while the cube is being handled is how people get hurt.
*/

#include "balance_task.h"

#include <math.h>
#include <stdbool.h>
#include <stdio.h>

#include "motor.h"
#include "pin.h"
#include "balance_control.h"
#include "balance_storage.h"
#include "cube_mode.h"
#include "battery_monitor.h"
#include "imu/orientation_task.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

static const char *TAG = "BALANCE";

#define BALANCE_TASK_STACK_SIZE     4096
#define BALANCE_TASK_PRIORITY       6       // above orientation_task's 5
#define BALANCE_CONTROL_PERIOD_MS   5       // 200 Hz, matches the design rate

// ---------------- Which edge, which wheel ----------------
// Balancing on an edge uses ONE wheel: the one whose spin axis is
// perpendicular to the tilt axis. X/roll is the default; change both
// together if you balance on a different edge.
#define BALANCE_MOTOR_PINS          s_motor_x_pins
#define BALANCE_ANGLE(euler)        ((euler).roll)
#define BALANCE_RATE(gyro)          ((gyro).x)

// The control law itself, its gains, the actuator mapping and the biased-wheel
// scheme all live in balance_control.h/.c so the PIL harness can run exactly
// the same code. This file is the runtime around it: state machine, safety
// trips, sensing and logging.

// ---------------- Balance point ----------------
// Measured on hardware, not derived: the cube stands on an edge, so upright
// is a nonzero Euler reading that depends on how the frame, wheels and
// battery actually sit. Captured once on first boot and kept in NVS - see
// balance_storage.h. A wrong offset drives the cube over instead of
// catching it, so this is the single most important number here.
//
// Set to 1 to ignore the stored value and re-run the capture (after moving
// hardware around, for instance). Ship at 0.
#define BALANCE_FORCE_RECAPTURE     0

// Capture completes once the cube has been held still - gyro magnitude
// under the threshold - for this many consecutive cycles. The offset is the
// mean angle over that window.
#define BALANCE_CAPTURE_STILL_RAD_S 0.05f
#define BALANCE_CAPTURE_STILL_CYC   200     // ~1 s at 200 Hz

static float s_theta_offset = 0.0f;         // loaded from NVS or captured

// ---------------- Data logging ----------------
// Streams the control loop as CSV for offline replay and parameter fitting
// by replay_balance_log.m. Decimated on purpose: printf blocks on the UART,
// and a stalled 200 Hz control loop means the cube falls. If control timing
// looks ragged, raise the divisor or set BALANCE_LOG_CSV to 0.
//
// Log rate costs fitting accuracy, because replay_balance_log differentiates
// the logged rate to get theta''. Measured against synthetic data of known
// parameters: 20 Hz underestimates a21 by ~12%, 100 Hz by ~6%, 200 Hz by
// ~4%. Use 10 for ordinary runs; drop to 2 for a dedicated parameter-ID run
// and watch that control timing still holds.
#define BALANCE_LOG_CSV             1
#define BALANCE_LOG_DECIMATION      10      // 200 Hz / 10 = 20 Hz

// Spin-up completes when the measured speed is within this of the bias.
#define BALANCE_SPINUP_TOL_RAD_S    25.0f
#define BALANCE_SPINUP_TIMEOUT_CYC  600     // ~3 s at 200 Hz

// ---------------- Engage / trip thresholds ----------------
#define BALANCE_CAPTURE_RAD         0.052f  // ~3 deg: engage window
#define BALANCE_CAPTURE_CYCLES      40      // ~200 ms held steady before arming
#define BALANCE_TILT_CUTOFF_RAD     0.35f   // ~20 deg: give up, brake
#define BALANCE_WHEEL_TRIP_RAD_S    (BALANCE_WHEEL_OMEGA_MAX * 1.05f)
#define BALANCE_BATTERY_MIN_V       13.2f   // 4S at 3.3 V/cell
#define BALANCE_IMU_STALE_CYCLES    20      // identical gyro this many cycles

// One encoder count at 200 Hz is ~6.3 rad/s, so the raw speed readout is
// coarsely quantized - smooth it before it reaches the gain.
#define BALANCE_ENC_COUNTS_PER_REV  200.0f
#define BALANCE_OMEGA_FILTER_ALPHA  0.3f

static const motor_pins_t s_motor_x_pins = {
    .pwm_pin = MOTOR_X_PWM_PIN,
    .dir_pin = MOTOR_X_DIR_PIN,
    .start_pin = MOTOR_X_START_PIN,
    .enc_a_pin = MOTOR_X_ENC_A_PIN,
    .enc_b_pin = MOTOR_X_ENC_B_PIN,
    .pwm_channel = LEDC_CHANNEL_0,
};

static motor_t          s_motor;
static balance_state_t  s_state = BALANCE_STATE_IDLE;
static balance_fault_t  s_fault = BALANCE_FAULT_NONE;
static float            s_omega_filtered;
static bool             s_dir_cw = true;

static SemaphoreHandle_t s_telemetry_mutex;
static balance_telemetry_t s_telemetry;

// Wheel speed from the counts accumulated since the last cycle. The count
// is cleared every read so PCNT never approaches its +/-32767 wrap.
static float balance_measure_omega(float dt_s)
{
    int32_t delta = motor_get_pulses(&s_motor);
    motor_clear_pulses(&s_motor);

    if (dt_s <= 0.0f)
    {
        return s_omega_filtered;
    }

    float raw = ((float)delta / BALANCE_ENC_COUNTS_PER_REV) * 2.0f * (float)M_PI / dt_s;
    s_omega_filtered += BALANCE_OMEGA_FILTER_ALPHA * (raw - s_omega_filtered);
    return s_omega_filtered;
}

// Brake AND drop the interlock: any path that gives up on balancing should
// leave the wheels physically unable to spin, not merely commanded to zero.
static void balance_brake(void)
{
    motor_stop(&s_motor);
    motor_set_armed(false);
}

static void balance_trip(balance_fault_t fault, const char *why)
{
    balance_brake();
    s_state = BALANCE_STATE_FAULT;
    s_fault = fault;
    ESP_LOGE(TAG, "FAULT: %s - wheel braked, reset to clear.", why);
}

// Drive the motor to whatever the control law decided, and latch the
// direction it chose for the next cycle's hysteresis.
static float balance_actuate(balance_command_t cmd)
{
    s_dir_cw = cmd.dir_cw;

    if (cmd.stopped)
    {
        motor_set_speed(&s_motor, 255);  // inverted duty: stopped
        return 0.0f;
    }

    motor_set_direction(&s_motor, cmd.dir_cw);
    // motor_set_speed is inverted: 0 = full, 255 = stopped.
    motor_set_speed(&s_motor, 255 - (int)((cmd.effort_pct * 255.0f) / 100.0f));
    return cmd.effort_pct;
}

static void balance_task_fn(void *arg)
{
    int64_t last_us = esp_timer_get_time();
    int64_t start_us = last_us;
    int     capture_count = 0;
    int     stale_count = 0;
    int     log_div = 0;
    float   capture_sum = 0.0f;
    vec3f_t prev_gyro = { 0 };
    int64_t last_log_us = last_us;

    if (s_state == BALANCE_STATE_CAPTURE)
    {
        ESP_LOGW(TAG, "No stored balance point - hold the cube balanced and still to capture it.");
    }
    else
    {
        ESP_LOGI(TAG, "IDLE - hold the cube near its balance point to engage.");
    }

#if BALANCE_LOG_CSV
    printf("BCSV,t_s,state,theta,theta_dot,omega,omega_cmd,effort\n");
#endif

    while (1)
    {
        vTaskDelay(pdMS_TO_TICKS(BALANCE_CONTROL_PERIOD_MS));

        imu_telemetry_t imu;
        orientation_task_get_latest(&imu);

        int64_t now_us = esp_timer_get_time();
        float   dt_s   = (float)(now_us - last_us) / 1000000.0f;
        last_us = now_us;

        const float theta_raw = BALANCE_ANGLE(imu.euler);
        const float theta     = theta_raw - s_theta_offset;
        const float theta_dot = BALANCE_RATE(imu.angular_velocity_rads);
        const float omega     = balance_measure_omega(dt_s);

        // --- IMU liveness: a live gyro is never bit-identical twice ---
        if (imu.angular_velocity_rads.x == prev_gyro.x &&
            imu.angular_velocity_rads.y == prev_gyro.y &&
            imu.angular_velocity_rads.z == prev_gyro.z)
        {
            stale_count++;
        }
        else
        {
            stale_count = 0;
        }
        prev_gyro = imu.angular_velocity_rads;

        float omega_cmd = 0.0f;
        float effort    = 0.0f;

        switch (s_state)
        {
        case BALANCE_STATE_CAPTURE:
        {
            balance_brake();

            const float gyro_mag = fabsf(imu.angular_velocity_rads.x) +
                                   fabsf(imu.angular_velocity_rads.y) +
                                   fabsf(imu.angular_velocity_rads.z);

            if (gyro_mag < BALANCE_CAPTURE_STILL_RAD_S)
            {
                capture_sum += theta_raw;
                capture_count++;
            }
            else
            {
                // Moved - start the still window over.
                capture_sum = 0.0f;
                capture_count = 0;
            }

            if ((now_us - last_log_us) > 500000)
            {
                last_log_us = now_us;
                ESP_LOGI(TAG, "CAPTURE  hold the cube balanced and still  (angle=%+.1f deg, still %d/%d)",
                         theta_raw * 180.0f / (float)M_PI,
                         capture_count, BALANCE_CAPTURE_STILL_CYC);
            }

            if (capture_count >= BALANCE_CAPTURE_STILL_CYC)
            {
                s_theta_offset = capture_sum / (float)capture_count;
                balance_offset_save(s_theta_offset);
                ESP_LOGW(TAG, "Balance point captured: %+.4f rad (%+.1f deg).",
                         s_theta_offset, s_theta_offset * 180.0f / (float)M_PI);
                capture_count = 0;
                s_state = BALANCE_STATE_IDLE;
                ESP_LOGI(TAG, "IDLE - hold near the balance point to engage.");
            }
            break;
        }

        case BALANCE_STATE_IDLE:
            balance_brake();

            // Nothing engages until the operator asks for it from the app.
            // Without a BALANCE command this state is a dead end, which is
            // the point: powering on never spins a wheel.
            if (cube_mode_get() != CUBE_MODE_BALANCE)
            {
                capture_count = 0;
                if ((now_us - last_log_us) > 2000000)
                {
                    last_log_us = now_us;
                    ESP_LOGI(TAG, "IDLE (mode=%s, motors disarmed)  theta=%+.1f deg",
                             cube_mode_name(cube_mode_get()),
                             theta * 180.0f / (float)M_PI);
                }
                break;
            }

            capture_count = (fabsf(theta) < BALANCE_CAPTURE_RAD) ? capture_count + 1 : 0;

            // Periodic readout so the balance point can be measured by hand.
            if ((now_us - last_log_us) > 500000)
            {
                last_log_us = now_us;
                ESP_LOGI(TAG, "IDLE  theta=%+.3f rad (%+.1f deg)",
                         theta, theta * 180.0f / (float)M_PI);
            }

            if (capture_count >= BALANCE_CAPTURE_CYCLES)
            {
                s_omega_filtered = 0.0f;
                s_dir_cw = true;
                capture_count = 0;
                motor_clear_pulses(&s_motor);
                // Arm only here - the one point where the controller is
                // genuinely ready to drive. motor_start() is a no-op while
                // disarmed, so the order matters.
                motor_set_armed(true);
                motor_start(&s_motor);
#if BALANCE_USE_WHEEL_BIAS
                // Engaging with a stopped wheel would present the controller
                // an omega~ error of -bias and provoke a huge first command.
                // Get the wheel to speed first, then close the loop.
                s_state = BALANCE_STATE_SPINUP;
                ESP_LOGW(TAG, "SPINUP - bringing wheel to %.0f rad/s bias.",
                         (double)BALANCE_WHEEL_BIAS_RAD_S);
#else
                s_state = BALANCE_STATE_ACTIVE;
                ESP_LOGW(TAG, "ACTIVE - closed loop engaged.");
#endif
            }
            break;

        case BALANCE_STATE_SPINUP:
            // Operator pulled the plug mid spin-up.
            if (cube_mode_get() != CUBE_MODE_BALANCE)
            {
                balance_brake();
                capture_count = 0;
                s_state = BALANCE_STATE_IDLE;
                ESP_LOGW(TAG, "IDLE commanded - disarmed.");
                break;
            }
            // Hold the bias open-loop until the wheel gets there. The cube is
            // still being held by hand at this point, so tilt is not yet a
            // trip condition - only a stuck wheel is.
            {
                balance_command_t cmd =
                    balance_map_speed(BALANCE_WHEEL_BIAS_RAD_S, s_dir_cw);
                omega_cmd = cmd.omega_cmd;
                effort    = balance_actuate(cmd);
            }

            if (fabsf(omega - BALANCE_WHEEL_BIAS_RAD_S) < BALANCE_SPINUP_TOL_RAD_S)
            {
                capture_count = 0;
                s_state = BALANCE_STATE_ACTIVE;
                ESP_LOGW(TAG, "ACTIVE - closed loop engaged (biased at %.0f rad/s).",
                         (double)BALANCE_WHEEL_BIAS_RAD_S);
            }
            else if (++capture_count > BALANCE_SPINUP_TIMEOUT_CYC)
            {
                balance_trip(BALANCE_FAULT_WHEEL_SPEED,
                             "wheel never reached bias speed");
            }
            break;

        case BALANCE_STATE_ACTIVE:
            // Checked before the safety trips so an operator stop is never
            // reported as a fault - it is a normal, expected exit.
            if (cube_mode_get() != CUBE_MODE_BALANCE)
            {
                balance_brake();
                capture_count = 0;
                s_state = BALANCE_STATE_IDLE;
                ESP_LOGW(TAG, "IDLE commanded - disarmed.");
                break;
            }
            if (fabsf(theta) > BALANCE_TILT_CUTOFF_RAD)
            {
                balance_trip(BALANCE_FAULT_TILT, "tilt past cutoff");
                break;
            }
            if (fabsf(omega) > BALANCE_WHEEL_TRIP_RAD_S)
            {
                balance_trip(BALANCE_FAULT_WHEEL_SPEED, "wheel overspeed");
                break;
            }
            if (stale_count > BALANCE_IMU_STALE_CYCLES)
            {
                balance_trip(BALANCE_FAULT_IMU_STALE, "IMU stopped updating");
                break;
            }
            {
                // 0.0f means "no reading yet" - don't trip on a missing sensor.
                float vbat = battery_monitor_get_voltage();
                if (vbat > 1.0f && vbat < BALANCE_BATTERY_MIN_V)
                {
                    balance_trip(BALANCE_FAULT_BATTERY, "pack below cutoff");
                    break;
                }
            }

            {
                balance_command_t cmd =
                    balance_control_step(theta, theta_dot, omega, s_dir_cw);
                omega_cmd = cmd.omega_cmd;
                effort    = balance_actuate(cmd);
            }
            break;

        case BALANCE_STATE_FAULT:
            balance_brake();
            break;
        }

        balance_telemetry_t status = {
            .state             = s_state,
            .fault             = s_fault,
            .theta_rad         = theta,
            .theta_dot_rad_s   = theta_dot,
            .wheel_omega_rad_s = omega,
            .omega_cmd_rad_s   = omega_cmd,
            .effort_pct        = effort,
        };

        xSemaphoreTake(s_telemetry_mutex, portMAX_DELAY);
        s_telemetry = status;
        xSemaphoreGive(s_telemetry_mutex);

#if BALANCE_LOG_CSV
        if (++log_div >= BALANCE_LOG_DECIMATION)
        {
            log_div = 0;
            printf("BCSV,%.3f,%d,%.5f,%.4f,%.2f,%.2f,%.1f\n",
                   (double)((float)(now_us - start_us) / 1000000.0f),
                   (int)s_state, (double)theta, (double)theta_dot,
                   (double)omega, (double)omega_cmd, (double)effort);
        }
#endif
    }
}

esp_err_t balance_task_start(void)
{
    s_telemetry_mutex = xSemaphoreCreateMutex();
    if (s_telemetry_mutex == NULL)
    {
        ESP_LOGE(TAG, "Failed to create telemetry mutex.");
        return ESP_ERR_NO_MEM;
    }

#if BALANCE_USE_WHEEL_BIAS
    // The clamp assumes a positive bias with headroom on both sides; outside
    // that range it would silently pin the command and the loop would have no
    // authority in one direction.
    if (BALANCE_WHEEL_BIAS_RAD_S <= BALANCE_WHEEL_MIN_RAD_S ||
        BALANCE_WHEEL_BIAS_RAD_S >= BALANCE_WHEEL_OMEGA_MAX)
    {
        ESP_LOGE(TAG, "Bias %.0f must sit strictly between min %.0f and max %.0f rad/s.",
                 (double)BALANCE_WHEEL_BIAS_RAD_S,
                 (double)BALANCE_WHEEL_MIN_RAD_S,
                 (double)BALANCE_WHEEL_OMEGA_MAX);
        return ESP_ERR_INVALID_ARG;
    }
    ESP_LOGW(TAG, "Biased-wheel scheme active: bias %.0f rad/s, command range [%.0f, %.0f].",
             (double)BALANCE_WHEEL_BIAS_RAD_S,
             (double)BALANCE_WHEEL_MIN_RAD_S,
             (double)BALANCE_WHEEL_OMEGA_MAX);
#endif

    motor_init(&s_motor, &BALANCE_MOTOR_PINS);
    balance_brake();   // start braked, engage only from IDLE

    // A stored balance point skips straight to IDLE; without one the task
    // starts in CAPTURE and measures it before it will ever engage.
#if BALANCE_FORCE_RECAPTURE
    s_state = BALANCE_STATE_CAPTURE;
#else
    s_state = (balance_offset_load(&s_theta_offset) == ESP_OK)
                  ? BALANCE_STATE_IDLE
                  : BALANCE_STATE_CAPTURE;
#endif

    BaseType_t ok = xTaskCreate(balance_task_fn, "balance_task",
                                BALANCE_TASK_STACK_SIZE, NULL,
                                BALANCE_TASK_PRIORITY, NULL);
    if (ok != pdPASS)
    {
        ESP_LOGE(TAG, "Failed to create balance task.");
        return ESP_ERR_NO_MEM;
    }

    return ESP_OK;
}

void balance_task_get_telemetry(balance_telemetry_t *out)
{
    if (s_telemetry_mutex == NULL)
    {
        *out = (balance_telemetry_t){ 0 };
        return;
    }

    xSemaphoreTake(s_telemetry_mutex, portMAX_DELAY);
    *out = s_telemetry;
    xSemaphoreGive(s_telemetry_mutex);
}
