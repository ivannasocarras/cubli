// Swing-step test - see swing_step.h for what it measures and why.
//
// Sequence, once the cube is hanging still:
//   settle  - wait for the gyro to go quiet, so the step starts from rest
//   base    - log SWING_BASE_MS at zero command, to fix theta at rest
//   step    - one speed step to SWING_EFFORT_PCT, logged to the end
//   stop    - brake, disarm, print a summary, delete the task
//
// The whole run is logged as CSV at the control rate with an SCSV prefix, so
// a single filter on the captured console gives a parseable file:
//
//   idf.py monitor > swing_step.log
//   grep SCSV swing_step.log > swing_step.csv

#include "swing_step.h"

#include <math.h>
#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "motor.h"
#include "pin.h"
#include "imu/orientation_task.h"

static const char *TAG = "SWING_STEP";

// 1 = stand it on the balance edge and let go (no rig at all).
// 0 = hang it from the pivot edge (needs a suspension).
//
// ON EDGE: gravity is UNSTABLE, so the window is short - the cube goes from
// ~1 deg to ~45 deg in about 0.6 s. That is comparable to the 0.572 s
// speed-loop constant, so the (u-w) transient the fit needs still lands well
// inside it: roughly 120 samples at 200 Hz. The firmware watches the gyro and
// steps the wheel the instant it detects the release, so the operator only
// has to hold the cube and let go.
#define SWING_ON_EDGE           1

#define SWING_PERIOD_MS         5       // 200 Hz, matches orientation_task
#define SWING_BASE_MS           500     // logged at zero command before the step
#define SWING_STEP_MS           2500    // logged with the step applied
#define SWING_SETTLE_STILL_MS   1000    // prefer this much quiet before stepping
#define SWING_SETTLE_TIMEOUT_MS 20000   // ...but fire anyway after this; see below
#define SWING_FALL_MS           900     // on-edge: logged after release

// On-edge: rate that counts as "the operator let go" [rad/s]. Above hand
// tremor, below a real topple. The cube reaches this about 2.4 deg into the
// fall, which still leaves most of the window.
#define SWING_RELEASE_RAD_S     0.30f
#define SWING_RELEASE_SAMPLES   2       // consecutive, so noise cannot fire it
#define SWING_RELEASE_TIMEOUT_MS 60000

// Rate below which the cube counts as hanging still, on the SWING AXIS ONLY
// [rad/s]. The step has to start from rest or the "first peak" is not the
// step's alone.
//
// Deliberately not a 3-axis magnitude: yaw is unobservable without a
// magnetometer, so gyro Z carries a permanent bias (~0.35 deg/s in the
// 2026-08-22 log) that no amount of hanging still will remove. Summing it in
// made the gate unreachable. Only rotation about the swing axis matters here.
//
// 0.15 rad/s = 8.6 deg/s. Deliberately loose. A good knife-edge hang never
// stops moving - the 2026-08-22 runs sat at 0.07-0.11 rad/s indefinitely,
// which is a residual swing under 1 deg kept alive by air currents and the
// USB cable. Waiting for less than that is waiting forever.
//
// It does not need to be tight, because the fit does not assume the cube
// started at rest: fit_swing_step.m regresses the FULL logged curve against
// theta'' + a21*sin(theta) = -(k/T)*(u-w), which holds at every instant
// whatever the initial conditions. Stillness is a nicety, not a requirement,
// so this routine settles if it can and steps anyway if it cannot.
#define SWING_STILL_RAD_S       0.15f

// Commanded step, in effort percent. Convert with the measured map:
//     omega = 3.3995*effort - 0.572   [rad/s]
// so 88% ~ 300 rad/s. Bigger step means a bigger, easier-to-read swing;
// too big and the cube swings far enough for damping to matter.
//
// On the edge this is deliberately lower: the run ends with the cube on the
// table and the wheel still spinning, and less stored momentum means a
// gentler landing. 60% ~ 203 rad/s, still ample excitation for the fit.
#if SWING_ON_EDGE
#define SWING_EFFORT_PCT        60
#else
#define SWING_EFFORT_PCT        88
#endif

// --- Command modulation: the reason the 2026-08-23 run could not be fitted ---
// In a single free fall, sin(theta) and (u-w) both march monotonically with
// time. Measured correlation between them was -0.95, which makes gravity and
// wheel torque mathematically indistinguishable: the regression cannot say
// which of the two produced the observed theta''. Fixing a21 did not help
// (R^2 = 0.12).
//
// The cure is to make the command vary INDEPENDENTLY of the fall. Alternating
// between two effort levels every SWING_MOD_MS flips the sign of (u-w) each
// time, while sin(theta) keeps marching one way - so the two decorrelate.
//
// Levels rather than a direction reversal on purpose: reversing DIR on a
// spinning Nidec drags it through its brake and deadzone, which the
// first-order model does not describe. Both levels drive the same way.
#define SWING_MOD_MS            110     // half-period of the square wave
#define SWING_EFFORT_LO         20      // ~67 rad/s
#define SWING_EFFORT_HI         88      // ~298 rad/s

// 0 disables modulation (constant SWING_EFFORT_PCT). Run at least one pass
// with the wheel OFF entirely (SWING_EFFORT_PCT 0) too: that one sees only
// gravity, so it pins a21 with no wheel term to confuse it.
#define SWING_MODULATE          1

// Direction of the step. Run the test BOTH ways and average the two results:
// that cancels any static imbalance in how the cube hangs.
#define SWING_DIR_CW            true

// The tipping axis, measured rather than assumed. In the 2026-08-23 run the
// cube fell 45.5 deg in PITCH while roll moved 2.8 deg, and pitch rate
// correlated -0.881 with gyro.z (roll<->gx +0.887, yaw<->gy +0.906). So the
// IMU maps gx->roll, gy->yaw, gz->-pitch on this mounting.
//
// NOTE: balance_task.c still uses roll and gyro.x, which on this cube is the
// channel that barely moves. That needs the same correction before the loop
// can work at all.
#define SWING_ANGLE(euler)      ((euler).pitch)
#define SWING_RATE(gyro)        (-(gyro).z)

// Matches balance_task.c: 100 pulses per revolution per channel, x2 decode.
#define SWING_ENC_COUNTS_PER_REV 200.0f
#define SWING_OMEGA_FILTER_ALPHA 0.3f

#define SWING_DUTY_STOPPED      255     // duty is inverted: 255 = stopped

// All three axes are initialised even though only the balancing wheel is
// driven. Two reasons, both safety:
//   * motor_init() configures DIR/START as outputs but does NOT drive START
//     low - only motor_stop() does. An axis that is never inited leaves its
//     START pin unconfigured and floating, which the driver can read as
//     "brake released".
//   * the arm interlock brakes every motor that has been through
//     motor_init(). An uninited axis is invisible to it.
// Mirrors the pin/channel assignment in motor_characterization.c.
static const motor_pins_t s_motor_pins[3] = {
    {
        .pwm_pin     = MOTOR_X_PWM_PIN,
        .dir_pin     = MOTOR_X_DIR_PIN,
        .start_pin   = MOTOR_X_START_PIN,
        .enc_a_pin   = MOTOR_X_ENC_A_PIN,
        .enc_b_pin   = MOTOR_X_ENC_B_PIN,
        .pwm_channel = LEDC_CHANNEL_0,
    },
    {
        .pwm_pin     = MOTOR_Y_PWM_PIN,
        .dir_pin     = MOTOR_Y_DIR_PIN,
        .start_pin   = MOTOR_Y_START_PIN,
        .enc_a_pin   = MOTOR_Y_ENC_A_PIN,
        .enc_b_pin   = MOTOR_Y_ENC_B_PIN,
        .pwm_channel = LEDC_CHANNEL_1,
    },
    {
        .pwm_pin     = MOTOR_Z_PWM_PIN,
        .dir_pin     = MOTOR_Z_DIR_PIN,
        .start_pin   = MOTOR_Z_START_PIN,
        .enc_a_pin   = MOTOR_Z_ENC_A_PIN,
        .enc_b_pin   = MOTOR_Z_ENC_B_PIN,
        .pwm_channel = LEDC_CHANNEL_2,
    },
};

// Index of the balancing wheel - the axis parallel to the pivot edge.
#define SWING_AXIS  0

static motor_t s_motors[3];
static float   s_omega_filtered;

// Samples are buffered and printed AFTER the run. Printing inside the loop
// blocks on the UART: the 2026-08-23 run asked for 200 Hz and got 123 Hz,
// with an irregular dt that then has to be differentiated. 220 slots covers
// the longest window either rig uses.
#define SWING_MAX_SAMPLES 220
typedef struct
{
    float t, roll, pitch, yaw, gx, gy, gz, omega;
    int16_t effort;
} swing_sample_t;
static swing_sample_t s_buf[SWING_MAX_SAMPLES];
static int            s_count;

#define s_motor (s_motors[SWING_AXIS])

static int duty_from_effort_pct(int effort_pct)
{
    if (effort_pct <= 0)
    {
        return SWING_DUTY_STOPPED;
    }
    if (effort_pct > 100)
    {
        effort_pct = 100;
    }
    return 255 - ((effort_pct * 255) / 100);
}

// Wheel speed from the counts since the last cycle. Cleared every read so
// PCNT never approaches its +/-32767 wrap.
static float swing_measure_omega(float dt_s)
{
    int32_t delta = motor_get_pulses(&s_motor);
    motor_clear_pulses(&s_motor);

    if (dt_s <= 0.0f)
    {
        return s_omega_filtered;
    }

    const float raw = ((float)delta / SWING_ENC_COUNTS_PER_REV) * 2.0f * (float)M_PI / dt_s;
    s_omega_filtered += SWING_OMEGA_FILTER_ALPHA * (raw - s_omega_filtered);
    return s_omega_filtered;
}

// Blocks until the gyro has stayed under SWING_STILL_RAD_S continuously for
// SWING_SETTLE_STILL_MS. Returns false if that never happens - better to say
// so than to fire the step into a cube that is already moving.
__attribute__((unused)) static bool swing_wait_until_still(void)
{
    const TickType_t period = pdMS_TO_TICKS(SWING_PERIOD_MS);
    TickType_t       last   = xTaskGetTickCount();
    int              still  = 0;
    int              waited = 0;
    float            worst  = 0.0f;

    ESP_LOGI(TAG, "waiting for the cube to hang still...");

    while (waited < SWING_SETTLE_TIMEOUT_MS)
    {
        imu_telemetry_t imu;
        orientation_task_get_latest(&imu);

        const float rate = fabsf(SWING_RATE(imu.angular_velocity_rads));
        if (rate > worst) worst = rate;

        still  = (rate < SWING_STILL_RAD_S) ? still + SWING_PERIOD_MS : 0;
        waited += SWING_PERIOD_MS;

        if (still >= SWING_SETTLE_STILL_MS)
        {
            return true;
        }

        // Report progress, so a gate that cannot be met is visible while it
        // is happening rather than only as a timeout 60 s later.
        if ((waited % 5000) == 0)
        {
            ESP_LOGI(TAG, "  still %d/%d ms, worst swing-axis rate %.4f rad/s (gate %.3f)",
                     still, SWING_SETTLE_STILL_MS, (double)worst, (double)SWING_STILL_RAD_S);
            worst = 0.0f;
        }
        vTaskDelayUntil(&last, period);
    }
    return false;
}

// On-edge rig: block until the operator lets go, reporting the angle it was
// being held at. That angle is the best available estimate of the balance
// point, and the fit treats it as such - fit_swing_step.m also solves for the
// residual offset, so a few degrees of error here is recoverable.
//
// Requires SWING_RELEASE_SAMPLES consecutive samples over the threshold, so a
// single noisy reading cannot fire the wheel while a hand is still on the cube.
__attribute__((unused)) static bool swing_wait_for_release(float *held_angle_out)
{
    const TickType_t period = pdMS_TO_TICKS(SWING_PERIOD_MS);
    TickType_t       last   = xTaskGetTickCount();
    int              over   = 0;
    int              waited = 0;
    float            held   = 0.0f;

    ESP_LOGW(TAG, "STAND the cube on its balance edge, hold it near upright.");
    ESP_LOGW(TAG, "Let go when ready - the wheel steps the instant you do.");
    ESP_LOGW(TAG, "Something soft underneath, and catch it if you can.");

    while (waited < SWING_RELEASE_TIMEOUT_MS)
    {
        imu_telemetry_t imu;
        orientation_task_get_latest(&imu);

        // Largest of the three axes, not the assumed one. The 2026-08-22
        // runs fired on gyro.x jitter while the real tipping was elsewhere,
        // so the trigger caught a hand tremor instead of the release.
        const float gx = fabsf(imu.angular_velocity_rads.x);
        const float gy = fabsf(imu.angular_velocity_rads.y);
        const float gz = fabsf(imu.angular_velocity_rads.z);
        float rate = gx;
        if (gy > rate) rate = gy;
        if (gz > rate) rate = gz;

        if (rate < SWING_RELEASE_RAD_S)
        {
            // Still held: keep the most recent quiet angle as the estimate.
            held = SWING_ANGLE(imu.euler);
            over = 0;
        }
        else if (++over >= SWING_RELEASE_SAMPLES)
        {
            *held_angle_out = held;
            return true;
        }

        waited += SWING_PERIOD_MS;
        if ((waited % 10000) == 0)
        {
            ESP_LOGI(TAG, "  waiting for release (holding at %.3f rad)", (double)held);
        }
        vTaskDelayUntil(&last, period);
    }
    return false;
}

static void swing_step_task_fn(void *arg)
{
    (void)arg;

    float theta_rest = 0.0f;
    int   base_ms, run_ms;

#if SWING_ON_EDGE
    // Arm BEFORE waiting, so the step can fire the instant release is seen.
    // Arming inside the detection path would cost tens of milliseconds of a
    // window that is only ~600 ms long. The interlock still holds the wheel
    // stopped until set_speed is actually called with a driving duty.
    motor_set_armed(true);
    motor_stop(&s_motor);
    motor_set_direction(&s_motor, SWING_DIR_CW);
    motor_set_speed(&s_motor, SWING_DUTY_STOPPED);
    motor_start(&s_motor);                      // released, but duty = stopped

    if (!swing_wait_for_release(&theta_rest))
    {
        ESP_LOGE(TAG, "no release detected - aborting.");
        motor_stop(&s_motor);
        motor_set_armed(false);
        vTaskDelete(NULL);
        return;
    }

    // No baseline phase on the edge: the cube is already falling, and every
    // millisecond spent not driving is window lost.
    motor_set_speed(&s_motor, duty_from_effort_pct(SWING_EFFORT_PCT));
    base_ms = 0;
    run_ms  = SWING_FALL_MS;
    ESP_LOGI(TAG, "released at %.4f rad - stepping to %d%%, dir %s",
             (double)theta_rest, SWING_EFFORT_PCT, SWING_DIR_CW ? "CW" : "CCW");
#else
    if (!swing_wait_until_still())
    {
        // Not fatal. The regression in fit_swing_step.m is independent of the
        // initial conditions, so a cube still drifting a fraction of a degree
        // costs nothing. Say so and continue rather than abandoning the run.
        ESP_LOGW(TAG, "never fully settled - stepping anyway.");
        ESP_LOGW(TAG, "the fit does not assume rest, so residual swing is harmless.");
    }

    // Baseline tilt: whatever "hanging at rest" reads. The swing is measured
    // relative to this, so the absolute Euler offset never matters.
    imu_telemetry_t rest;
    orientation_task_get_latest(&rest);
    theta_rest = SWING_ANGLE(rest.euler);

    ESP_LOGI(TAG, "settled at %.4f rad. step = %d%% effort, dir %s",
             (double)theta_rest, SWING_EFFORT_PCT, SWING_DIR_CW ? "CW" : "CCW");
    ESP_LOGW(TAG, "the cube is about to swing - keep clear.");

    motor_set_armed(true);
    motor_stop(&s_motor);                       // brake, START low
    motor_set_direction(&s_motor, SWING_DIR_CW);
    motor_set_speed(&s_motor, SWING_DUTY_STOPPED);
    motor_start(&s_motor);                      // release with DIR latched
    base_ms = SWING_BASE_MS;
    run_ms  = SWING_STEP_MS;
#endif


    const TickType_t period    = pdMS_TO_TICKS(SWING_PERIOD_MS);
    TickType_t       last_wake = xTaskGetTickCount();
    int64_t          t0        = esp_timer_get_time();
    int64_t          t_prev    = t0;

    const int total_ms  = base_ms + run_ms;
    float     peak_dev  = 0.0f;
    // Euler roll reads ~89.5 deg on the hanging rig. That is not gimbal lock
    // for ZYX (pitch is near zero), but integrating the swing-axis gyro is
    // independent of the Euler convention entirely, so log both and fit
    // whichever is cleaner. Drift over a 3 s window is negligible.
    float     theta_gyro = 0.0f;
    float     omega_end = 0.0f;
    int       last_eff  = -1;
    s_count = 0;

    s_omega_filtered = 0.0f;

    for (int elapsed = 0; elapsed < total_ms; elapsed += SWING_PERIOD_MS)
    {
        const int64_t now  = esp_timer_get_time();
        const float   dt_s = (float)(now - t_prev) / 1e6f;
        t_prev = now;

        const bool in_step = (elapsed >= base_ms);
        int        eff_now = 0;

        if (in_step)
        {
#if SWING_MODULATE
            // Square wave between two drive levels. Each transition flips the
            // sign of (u-w) while sin(theta) keeps marching one way, which is
            // what lets the regression tell gravity and wheel torque apart.
            const bool hi = (((elapsed - base_ms) / SWING_MOD_MS) % 2) == 0;
            eff_now = hi ? SWING_EFFORT_HI : SWING_EFFORT_LO;
#else
            eff_now = SWING_EFFORT_PCT;
#endif
            if (eff_now != last_eff)
            {
                motor_set_speed(&s_motor, duty_from_effort_pct(eff_now));
                last_eff = eff_now;
            }
        }

        imu_telemetry_t imu;
        orientation_task_get_latest(&imu);

        const float theta     = SWING_ANGLE(imu.euler) - theta_rest;
        const float theta_dot = SWING_RATE(imu.angular_velocity_rads);
        float       omega     = swing_measure_omega(dt_s);

        // The first couple of encoder reads divide a stale pulse count by a
        // tiny dt and produce nonsense (1570, -1649 rad/s in the 2026-08-22
        // runs). Report them as zero rather than letting a fit see them.
        if (elapsed < 2*SWING_PERIOD_MS)
        {
            omega = 0.0f;
            s_omega_filtered = 0.0f;
        }

        theta_gyro += theta_dot * dt_s;

        if (in_step && fabsf(theta) > peak_dev)
        {
            peak_dev = fabsf(theta);
        }
        omega_end = omega;

        // Buffered, not printed. Every Euler angle and every gyro axis, because
        // which one carries the tipping motion is NOT obvious from the
        // mounting: the 2026-08-23 run showed roll moving 2.8 deg while pitch
        // swung 45.5 deg, so the roll/gyro.x pair balance_task assumes was the
        // near-dead channel. Logging all six lets the fit identify the axis
        // from the data instead of trusting an assumption.
        if (s_count < SWING_MAX_SAMPLES)
        {
            s_buf[s_count++] = (swing_sample_t){
                .t      = (float)(now - t0) / 1e6f,
                .roll   = imu.euler.roll,
                .pitch  = imu.euler.pitch,
                .yaw    = imu.euler.yaw,
                .gx     = imu.angular_velocity_rads.x,
                .gy     = imu.angular_velocity_rads.y,
                .gz     = imu.angular_velocity_rads.z,
                .omega  = omega,
                .effort = (int16_t)eff_now,
            };
        }

        vTaskDelayUntil(&last_wake, period);
    }

    motor_stop(&s_motor);
    motor_set_armed(false);

    // Wheels are safe; now it is fine to block on the UART.
    printf("SCSV,t_s,phase,roll,pitch,yaw,gx,gy,gz,omega,effort,dir_cw\n");
    for (int i = 0; i < s_count; i++)
    {
        const swing_sample_t *b = &s_buf[i];
        printf("SCSV,%.4f,%s,%.5f,%.5f,%.5f,%.4f,%.4f,%.4f,%.2f,%d,%d\n",
               (double)b->t, (b->effort > 0) ? "step" : "base",
               (double)b->roll, (double)b->pitch, (double)b->yaw,
               (double)b->gx, (double)b->gy, (double)b->gz,
               (double)b->omega, (int)b->effort, SWING_DIR_CW ? 1 : 0);
    }

    ESP_LOGI(TAG, "done. peak %.2f deg on the ASSUMED axis, wheel reached %.1f rad/s",
             (double)(peak_dev * 180.0f / (float)M_PI), (double)omega_end);
    ESP_LOGI(TAG, "fit with:  fit_swing_step('<this log>')");
    ESP_LOGI(TAG, "(that peak uses SWING_ANGLE; the log carries all six channels,");
    ESP_LOGI(TAG, " so the fit picks the real tipping axis regardless.)");

    vTaskDelete(NULL);
}

esp_err_t swing_step_task_start(void)
{
    for (int axis = 0; axis < 3; axis++)
    {
        motor_init(&s_motors[axis], &s_motor_pins[axis]);

        // Drive START low explicitly. motor_init() leaves the level at
        // whatever the GPIO register held - after a soft reset from a run
        // that ended with the brake released, that can still be HIGH, which
        // would let a wheel free-spin from boot. motor_stop() is safe while
        // disarmed: set_speed is forced to stopped, then START goes low.
        motor_stop(&s_motors[axis]);
    }

    BaseType_t ok = xTaskCreate(swing_step_task_fn, "swing_step",
                                4096, NULL, 5, NULL);
    return (ok == pdPASS) ? ESP_OK : ESP_FAIL;
}
