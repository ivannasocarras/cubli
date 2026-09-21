/*
Single-axis edge balancing: runs the discrete LQR from
cubli_LQR_controller/edge_balance_model.m at 200 Hz on one reaction wheel.

State fed to the gain is x = [theta, theta_dot, wheel_omega]:
    theta       tilt error from the BALANCE POINT, measured on euler.PITCH
                (not from euler zero - the cube stands on an edge, so
                upright is a nonzero Euler reading, ~0.80 rad here,
                captured on first boot and kept in NVS; see
                balance_storage.h)
    theta_dot   tilt rate, straight off the gyro as +gyro.y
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

// If the scheduler tick is too slow to resolve the control period,
// pdMS_TO_TICKS() truncates to 0, vTaskDelayUntil never blocks, and this task
// free-spins - flooding the UART until the watchdog kills it. Catch that at
// compile time rather than in the field. Needs CONFIG_FREERTOS_HZ >= 200.
_Static_assert(pdMS_TO_TICKS(BALANCE_CONTROL_PERIOD_MS) >= 1,
               "FreeRTOS tick too slow for the control period - raise CONFIG_FREERTOS_HZ");

// ---------------- Which edge, which wheel ----------------
// Balancing on an edge uses ONE wheel: the one whose spin axis is
// perpendicular to the tilt axis. Change these together if you balance on a
// different edge.
//
// The tilt axis is PITCH on this cube, and its rate is +gyro.y. Measured by
// the 2026-08-25 rock test (CUBLI_MODE_ROCK_TEST + fit_rock_test.py): gy vs
// d(pitch)/dt has slope +1.027, correlation +0.980; the joint fit over all
// three axes gives d(pitch)/dt = +0.01*gx +1.03*gy +0.21*gz, R^2 0.96.
//
// This file previously used -gyro.z, chosen on 2026-08-23 because it
// CORRELATED with the pitch fall at -0.881. Correlation is scale-blind: gz
// is a ~10% cross-axis projection of the real rate (rock-test slope -10.5,
// i.e. it must be scaled 10x to explain the motion). In the 2026-08-25
// balance runs it carried 14% of the amplitude at correlation 0.17 - the
// LQR's damping term was multiplying noise, and the loop flew with position
// feedback only. Pick sensor axes by SLOPE, never by correlation alone.
//
// gy carries the largest standing bias of the three (~0.006-0.011 rad/s),
// but the per-boot gyro calibration and the online bias estimate remove it;
// the residual costs |K[1]|*0.006 ~ 12 rad/s of command offset, noise-level
// against w_max = 317.
//
// X is confirmed as the right wheel: driving it produced real torque about
// pitch in the 2026-08-23 runs (fitted k = I2/J with R^2 = 0.93).
#define BALANCE_MOTOR_PINS          s_motor_x_pins
#define BALANCE_ANGLE(euler)        ((euler).pitch)
#define BALANCE_RATE(gyro)          ((gyro).y)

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
//
// TEMPORARILY 1 on 2026-08-23: the stored 0.7521 rad was captured while
// MADGWICK_BETA was still 0.1, with the fused pitch drifting 1-2 deg/s. The
// capture averages a 1 s window, so the whole window drifted together and the
// span gate could not see it - the stored point can be a degree or two out.
// That showed up as the engage counter reaching 38/40 and falling back:
// theta was parked at the EDGE of the window rather than centred, because the
// target was displaced. Re-capture at beta = 0.01, then set this back to 0.
#define BALANCE_FORCE_RECAPTURE     0

// ---------------- Auto-arm ----------------
// With this set, the cube asks for BALANCE mode by itself once the
// orientation filter has acquired - no app or WebSocket command needed.
// Power on, leave the cube still through the gyro calibration, stand it on
// its edge, and the normal engage gate takes it from there: the wheel still
// only spins after theta has been held inside the engage window for 200 ms.
//
// Gated on orientation_task_is_acquired() because during acquisition the
// fused pitch SWEEPS from identity to the true attitude, passing straight
// through the engage window with the cube already standing on its edge -
// arming on that transient would capture a garbage run trim and drive the
// wheel against an angle the cube never held.
//
// The request is made ONCE. The app can still command IDLE afterwards and
// the cube stays disarmed - auto-arm never fights the operator - and a
// FAULT still latches until reset like always. Set to 0 to restore
// arm-by-command-only.
#define BALANCE_AUTO_ARM            1

// The wheels ramp rate during an active run reads the residual error 
// theta_bias = k * omega_dot / a21
// August 23, 2026 run: omega_dot = -82.3 rad/s^2 (R^2 0.78), k =  0.0059, a21 = 68.4
//                      theta_bias = 0.0071 rad = 0.41 deg
// IF RAMP GETS WORSE IGNORE THIS VALUE 
// ZEROED 2026-08-23. Every omega_dot measurement this was derived from was
// taken with MADGWICK_BETA = 0.1, where the fused pitch was walking away from
// the gyro at 1-2 deg/s. The wheel was ramping to chase a drifting reference,
// not a mis-placed balance point, so the "bias" those runs reported was the
// filter, not the geometry.
//
// It was also aiming outside the band the cube physically stands in: 0.0065
// rad = 0.37 deg against a contact-patch half-band of ~0.27 deg, which matches
// the observation that the loop refused to engage while the cube was visibly
// standing on its own.
//
// Re-derive with fit_ramp.py once the drift line reads a few tenths of a
// deg/s, and only then put a value back here.
#define BALANCE_TRIM_RAD 0.0f

// ---------------- Engage-time trim ----------------
// A CONSTANT trim cannot fix the balance point on this cube: across the
// 2026-08-24/25 logs the free-standing angle reads anywhere from +0.9 to
// -3.0 deg against the stored point (median ~-1.4 deg), varying run to run
// with how the edge seats. Meanwhile the contact patch is only +/-0.27 deg
// wide, and 0.02 rad of reference error alone commands w_max (|K[0]|*0.02 =
// 320 rad/s) - the wind-up that ended every logged run.
//
// But the cube itself reports the right answer every time it engages: to
// pass the engage gate it must sit still near the stored point for ~200 ms,
// and wherever it is actually resting IS over the contact patch. So the
// reference for the run is taken from a low-passed average of theta over the
// engage window, captured at the moment the loop arms. The stored NVS point
// still decides WHERE the engage window is; this trim only re-centres the
// regulation target inside it, so it is bounded by BALANCE_CAPTURE_RAD.
#define BALANCE_ENGAGE_TRIM_ALPHA   0.05f   // ~0.1 s settle at 200 Hz

// ---------------- Wheel unloading ----------------
// The engage trim is only good to a few tenths of a degree, and an LQR has
// no integrator: a residual reference error e parks the loop at a steady
// wheel speed instead of zero. From the control law at equilibrium (wheel
// speed settled, u = omega): omega_e = K0/(1-|K2|) * (-e) ~ -15200*e. The
// first full 30 s balance (2026-08-25, run 220922) sat at omega = -130
// rad/s from e ~ +0.49 deg - stable, but 40% of the recovery momentum in
// one direction gone.
//
// So omega IS the reference-error sensor, ~15200 rad/s per rad. Leak it
// back into the trim with a ~5 s time constant: 10x slower than the 0.5 s
// closed-loop mode, so it cannot destabilize the fast loop, and slow enough
// that the omega transient from a disturbance recovery barely moves it.
// Steady state: omega -> 0, wheel centred, full +/-317 headroom both ways.
//
// DISABLED 2026-08-25, same evening it went in. With it enabled, three runs
// in a row (221150/221417/221515) died the same new way: omega running away
// exponentially at ~1.8/s doubling-rate while theta held near zero, ending
// in saturation and a tilt fault inside 5-7 s. Without it, the immediately
// preceding run 220922 balanced the full 30 s capture and took light
// touches. The linearized model does NOT predict this - it puts the
// unloader's destabilizing contribution at ~0.2/s against a 1.9/s stable
// margin - which means the model is missing something real (leading
// suspect: inside the rounded edge's contact patch the wheel-to-body
// coupling that stabilizes the omega subsystem largely vanishes, and that
// subsystem alone is unstable at exactly (|K2|-1)/T = 1.8/s). Do not
// re-enable on a hunch: first reproduce the parked-wheel state, then step
// the trim MANUALLY and watch omega respond, and only then close this loop,
// slowly, with the mechanism understood.
#define BALANCE_UNLOAD_ENABLE       0
#define BALANCE_UNLOAD_E_PER_OM     6.6e-5f // rad of trim per rad/s of omega
#define BALANCE_UNLOAD_TAU_S        5.0f
// The unloader may walk the trim beyond the engage window - the true rest
// point wanders +/-1.5 deg run to run - but never past the tilt the wheel
// can actually hold (2.7 deg static).
#define BALANCE_TRIM_MAX_RAD        0.035f

// Capture completes once the cube has been held still for this many
// consecutive cycles. The offset is the mean angle over that window.
//
// Stillness is judged on a LOW-PASSED rate about the BALANCE AXIS ONLY, not
// on the instantaneous sum of all three gyro axes. Both parts matter, and
// both were learned from a capture that sat at 0/200 for 13 s on 2026-08-23
// while the angle held steady to +/-0.15 deg:
//
//   * Only rotation about the balance axis can corrupt the angle being
//     captured. gx and gy just add noise, and gy carries a standing bias of
//     ~0.011 rad/s (it is what makes yaw drift), so summing all three spends
//     most of the budget on rates that do not matter.
//
//   * A test on the INSTANTANEOUS rate that resets the counter on a single
//     sample can essentially never accumulate 200 consecutive hits at 200 Hz:
//     one noise spike in a whole second is enough to start over. Filtering
//     first makes the test measure sustained motion, which is the actual
//     question, instead of per-sample noise.
#define BALANCE_CAPTURE_STILL_RAD_S 0.05f
#define BALANCE_CAPTURE_STILL_CYC   200     // ~1 s at 200 Hz
#define BALANCE_STILL_FILTER_ALPHA  0.05f   // ~0.1 s settle on |theta_dot|

// ...and the ANGLE itself must not wander across the window. A rate gate
// alone cannot catch a slow drift: the 2026-08-23 capture completed while the
// angle slid 3.8 -> 7.6 deg, and stored 3.8 deg for a balance point that
// should have been ~43 deg. Gating on the span of the angle enforces the
// thing actually being measured - that the cube is genuinely parked.
#define BALANCE_CAPTURE_SPAN_RAD    0.017f  // ~1 deg of drift across the window

// ...and the angle has to be PLAUSIBLE for a cube standing on its edge.
// Stillness and span alone are trivially satisfied by a cube lying on the
// bench - which is exactly what happened on the first forced re-capture: the
// gate passed within a second of boot and stored -1.7 deg, the flat attitude.
//
// Geometry pins the real value: a cube balanced on an edge has its centre of
// mass directly over that edge, which is 45 deg from flat. This cube measured
// 43.1 deg, the difference being the battery offsetting the centre of mass.
// A +/-15 deg gate accepts anything reasonable while firmly rejecting flat
// (0 deg) and face-down (90 deg).
#define BALANCE_CAPTURE_EXPECT_RAD  0.785f  // 45 deg: cube on an edge
#define BALANCE_CAPTURE_TOL_RAD     0.262f  // +/-15 deg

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
// Engage window. Must be WIDER than the band in which the cube physically
// stands unaided, or it can never be met: a real edge has a contact patch a
// millimetre or two across, and anywhere the centre of mass sits over it the
// normal force holds the cube up. That band is +/- (w/2)/l, which for a 1 mm
// edge and l = 0.1075 m is +/- 0.27 deg.
//
// 0.004 rad (0.23 deg) was tried and is INSIDE that band - 8 of 13 runs never
// engaged, and one refused while the cube was visibly standing on its own.
// 0.010 rad = 0.57 deg clears it.
//
// It also has to stay inside the controller's linear range, or the loop arms
// already railed: the command hits w_max at |K[0]|*theta = 317, i.e. 1.14 deg.
#define BALANCE_CAPTURE_RAD         0.010f  // ~0.57 deg: engage window
#define BALANCE_CAPTURE_CYCLES      40      // ~200 ms held steady before arming
#define BALANCE_ENGAGE_LEAK         4       // cycles lost per sample outside
#define BALANCE_TILT_CUTOFF_RAD     0.35f   // ~20 deg: give up, brake
#define BALANCE_WHEEL_TRIP_RAD_S    (BALANCE_WHEEL_OMEGA_MAX * 1.05f)
#define BALANCE_BATTERY_MIN_V       13.2f   // 4S at 3.3 V/cell
#define BALANCE_IMU_STALE_CYCLES    20      // identical gyro this many cycles

// One encoder count at 200 Hz is ~6.3 rad/s, so the raw speed readout is
// coarsely quantized - smooth it before it reaches the gain.
#define BALANCE_ENC_COUNTS_PER_REV  200.0f
#define BALANCE_OMEGA_FILTER_ALPHA  0.3f

// The tilt rate is low-passed too, and for a different reason: the command
// rails at |theta_dot| = w_max/|K[1]| = 0.166 rad/s - a hard constraint of
// this actuator, since any stabilizing gain for a plant this weak is about
// this large (the R-sweep moves K by <2%). Meanwhile the raw gy channel
// carries +/-0.12-0.15 rad/s of motor-vibration hash (measured at engage in
// the 2026-08-25 runs, wheel stopped), so unfiltered the loop is a relay
// slamming rail to rail on noise alone - and its own torque reversals feed
// the vibration it is reacting to.
//
// alpha = 0.2 at 200 Hz is fc ~ 7 Hz: white-noise std drops to sqrt(a/(2-a))
// = 0.33x (the hash lands at ~0.04, inside the rail), and the closed-loop
// spectral radius computed against the measured plant moves 0.9905 -> 0.9900.
// The sample-to-sample sign alternation in the logs puts the hash near
// Nyquist, where the EMA attenuates hardest.
#define BALANCE_RATE_FILTER_ALPHA   0.2f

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
static float            s_rate_filtered;    // low-passed tilt rate for the gain
static bool             s_dir_cw = true;
static float            s_run_trim;         // engage-time trim, 0 while IDLE

static SemaphoreHandle_t s_telemetry_mutex;
static balance_telemetry_t s_telemetry;

// Wheel speed from the counts accumulated since the last cycle. The count
// is cleared every read so PCNT never approaches its +/-32767 wrap.
//
// NEGATED: the encoder counts opposite to the command convention (dir_cw=1,
// i.e. a positive omega_cmd, produces negative counts - the old
// characterization warning "commanded u must be signed to match or (u-w) is
// nonsense", finally caught in closed loop). Every 2026-08-25 run shows
// omega ramping AGAINST the command's sign. The tilt path survives it - the
// direction and torque inversions cancel there, which is why the loop
// balances at all - but the wheel-speed feedback enters the gain with the
// wrong sign, and against the measured plant that flips the closed loop from
// stable (max|z| = 0.9905) to slowly UNSTABLE (max|z| = 1.0115, ~0.5 s
// doubling): the slow wandering oscillation that ended every run.
static float balance_measure_omega(float dt_s)
{
    int32_t delta = motor_get_pulses(&s_motor);
    motor_clear_pulses(&s_motor);

    if (dt_s <= 0.0f)
    {
        return s_omega_filtered;
    }

    float raw = -((float)delta / BALANCE_ENC_COUNTS_PER_REV) * 2.0f * (float)M_PI / dt_s;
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
    float   still_rate  = 0.0f;    // low-passed |theta_dot|, see CAPTURE below
    float   engage_ema  = 0.0f;    // low-passed theta over the engage window
    float   theta_gyro  = 0.0f;    // gyro-only reference angle, see below
    float   capture_min = 0.0f;
    float   capture_max = 0.0f;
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
    // theta_gyro is appended, not inserted, so existing logs and the tools that
    // parse them by column index keep working unchanged.
    printf("BCSV,t_s,state,theta,theta_dot,omega,omega_cmd,effort,theta_gyro\n");
#endif

    // Fixed-period scheduling: the wake time advances by exactly one period
    // each cycle regardless of how long the work took, so the loop holds 200 Hz
    // instead of drifting by its own execution time. Requires a tick fast
    // enough to resolve the period - see CONFIG_FREERTOS_HZ (1 kHz).
    TickType_t next_wake = xTaskGetTickCount();
    const TickType_t period_ticks = pdMS_TO_TICKS(BALANCE_CONTROL_PERIOD_MS);

#if BALANCE_AUTO_ARM
    bool auto_arm_done = false;
#endif

    while (1)
    {
        vTaskDelayUntil(&next_wake, period_ticks);

#if BALANCE_AUTO_ARM
        // One-shot: request BALANCE once the attitude is trustworthy. After
        // this the operator owns the mode - an IDLE command stays IDLE.
        if (!auto_arm_done && orientation_task_is_acquired())
        {
            auto_arm_done = true;
            if (cube_mode_get() == CUBE_MODE_IDLE)
            {
                cube_mode_set(CUBE_MODE_BALANCE);
                ESP_LOGW(TAG, "AUTO-ARM: BALANCE requested - stand the cube "
                              "on its edge to engage.");
            }
        }
#endif

        imu_telemetry_t imu;
        orientation_task_get_latest(&imu);

        int64_t now_us = esp_timer_get_time();
        float   dt_s   = (float)(now_us - last_us) / 1000000.0f;
        last_us = now_us;

        const float theta_raw = BALANCE_ANGLE(imu.euler);
        const float theta     = theta_raw - s_theta_offset - BALANCE_TRIM_RAD
                              - s_run_trim;
        const float theta_dot_raw = BALANCE_RATE(imu.angular_velocity_rads);
        s_rate_filtered += BALANCE_RATE_FILTER_ALPHA *
                           (theta_dot_raw - s_rate_filtered);
        const float theta_dot = s_rate_filtered;
        const float omega     = balance_measure_omega(dt_s);

        // Independent orientation reference: integrate the gyro alone, zeroed
        // each time the loop engages. theta comes from the Madgwick fusion,
        // theta_gyro from dead reckoning, and over a run they should track.
        //
        // A steady DIVERGENCE between them is the filter being pulled off true
        // by the accelerometer - which, while balancing, measures the cube's own
        // acceleration as well as gravity and so reports a "down" that is not
        // down. MADGWICK_BETA = 0.1 gives that pull 5.7 deg/s of authority,
        // against a measured gyro drift of only 0.057 deg/s on this axis: a
        // hundred times more than is needed to do the honest job.
        //
        // This is logged to test exactly that. If (theta - theta_gyro) grows
        // steadily across a run, lower beta. If the two track, the filter is
        // innocent and whatever ends the good runs is elsewhere.
        if (s_state == BALANCE_STATE_ACTIVE)
        {
            // The RAW rate on purpose: this reference exists to audit the
            // fused angle, so it must not inherit the control-path filter.
            theta_gyro += theta_dot_raw * dt_s;
        }
        else
        {
            theta_gyro = 0.0f;
        }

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

            still_rate += BALANCE_STILL_FILTER_ALPHA *
                          (fabsf(theta_dot) - still_rate);

            if (capture_count == 0)
            {
                capture_min = theta_raw;
                capture_max = theta_raw;
            }
            const float lo = (theta_raw < capture_min) ? theta_raw : capture_min;
            const float hi = (theta_raw > capture_max) ? theta_raw : capture_max;

            const bool plausible =
                fabsf(fabsf(theta_raw) - BALANCE_CAPTURE_EXPECT_RAD) < BALANCE_CAPTURE_TOL_RAD;

            if (still_rate < BALANCE_CAPTURE_STILL_RAD_S &&
                (hi - lo) < BALANCE_CAPTURE_SPAN_RAD &&
                plausible)
            {
                capture_min = lo;
                capture_max = hi;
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
                // gyro_all is shown alongside the balance-axis rate because
                // the two can disagree: rotating the cube about another axis
                // sweeps the angle while leaving -gz near zero, which reads as
                // "still" but is not.
                const float gyro_all = fabsf(imu.angular_velocity_rads.x) +
                                       fabsf(imu.angular_velocity_rads.y) +
                                       fabsf(imu.angular_velocity_rads.z);
                ESP_LOGI(TAG, "CAPTURE  stand it on its EDGE and hold still  "
                              "(angle=%+.1f deg%s, rate=%.3f (all axes %.3f), "
                              "span=%.2f deg, still %d/%d)",
                         (double)(theta_raw * 180.0f / (float)M_PI),
                         plausible ? "" : " NOT ON EDGE",
                         (double)still_rate, (double)gyro_all,
                         (double)((capture_max - capture_min) * 180.0f / (float)M_PI),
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

            // Leaky, not all-or-nothing. Requiring 40 CONSECUTIVE samples
            // inside the window means one noise spike in 200 ms starts over,
            // which is the same trap the CAPTURE stillness gate fell into.
            // Backing off by BALANCE_ENGAGE_LEAK instead still demands the cube
            // be genuinely centred - the counter cannot climb unless hits
            // outnumber misses 4:1 - without letting a single sample veto it.
            if (fabsf(theta) < BALANCE_CAPTURE_RAD)
            {
                // Track where the cube is actually resting while it earns the
                // engage count - this becomes the run's regulation target.
                // Seeded on the first hit so a stale value from a drained
                // window never has to be averaged away.
                engage_ema = (capture_count == 0)
                             ? theta
                             : engage_ema + BALANCE_ENGAGE_TRIM_ALPHA *
                                            (theta - engage_ema);
                capture_count++;
            }
            else
            {
                capture_count = (capture_count > BALANCE_ENGAGE_LEAK)
                                ? capture_count - BALANCE_ENGAGE_LEAK : 0;
            }

            // Periodic readout so the balance point can be measured by hand.
            if ((now_us - last_log_us) > 500000)
            {
                last_log_us = now_us;
                ESP_LOGI(TAG, "IDLE  theta=%+.3f rad (%+.2f deg), engage %d/%d "
                              "(window %.2f deg)",
                         (double)theta, (double)(theta * 180.0f / (float)M_PI),
                         capture_count, BALANCE_CAPTURE_CYCLES,
                         (double)(BALANCE_CAPTURE_RAD * 180.0f / (float)M_PI));
            }

            if (capture_count >= BALANCE_CAPTURE_CYCLES)
            {
                // From here on the loop regulates about where the cube was
                // resting, not the stored point. Clamped to the engage window
                // it was measured in, so a bad sample can never move the
                // target further than the gate already allowed the cube to be.
                s_run_trim = engage_ema;
                if (s_run_trim >  BALANCE_CAPTURE_RAD) s_run_trim =  BALANCE_CAPTURE_RAD;
                if (s_run_trim < -BALANCE_CAPTURE_RAD) s_run_trim = -BALANCE_CAPTURE_RAD;
                ESP_LOGW(TAG, "Run trim %+.4f rad (%+.2f deg) from the engage window.",
                         (double)s_run_trim,
                         (double)(s_run_trim * 180.0f / (float)M_PI));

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
                s_run_trim = 0.0f;   // IDLE gates against the stored point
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
                s_run_trim = 0.0f;   // IDLE gates against the stored point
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

#if BALANCE_UNLOAD_ENABLE
            // Wheel unloading: a parked wheel speed is a read-out of the
            // residual reference error (see BALANCE_UNLOAD_E_PER_OM above);
            // bleed it into the trim so the wheel re-centres on zero.
            s_run_trim -= omega * (BALANCE_UNLOAD_E_PER_OM / BALANCE_UNLOAD_TAU_S) * dt_s;
            if (s_run_trim >  BALANCE_TRIM_MAX_RAD) s_run_trim =  BALANCE_TRIM_MAX_RAD;
            if (s_run_trim < -BALANCE_TRIM_MAX_RAD) s_run_trim = -BALANCE_TRIM_MAX_RAD;
#endif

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
            printf("BCSV,%.3f,%d,%.5f,%.4f,%.2f,%.2f,%.1f,%.5f\n",
                   (double)((float)(now_us - start_us) / 1000000.0f),
                   (int)s_state, (double)theta, (double)theta_dot,
                   (double)omega, (double)omega_cmd, (double)effort,
                   (double)theta_gyro);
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
