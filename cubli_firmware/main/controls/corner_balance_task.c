/*
Corner (vertex) balancing: runs the 3-wheel discrete LQR from
cubli_LQR_controller/corner_balance_model.m at 200 Hz.

State fed to the gain is x = [theta1, theta2, theta1', theta2', w1, w2, w3]:
    theta       tilt off the stored corner balance point, resolved on the
                model's tilt axes by imu/corner_tilt.c. NOT Euler angles: a
                cube on a corner is nowhere near a clean roll/pitch/yaw pose.
    theta_dot   tilt rates, gyro resolved on the same axes, low-pass filtered
    w           measured wheel speeds in SIGNED wheel coordinates

Everything reaching the gain is in the model's signed-wheel frame (see
corner_balance_control.h). This file converts at the two boundaries: measured
wheel speed is multiplied by wheel_sign, and each command is multiplied by
wheel_sign again on the way out.

Safety model, inherited wholesale from balance_task.c: start braked, engage
only once the cube is held near its balance point, latch into FAULT (all
wheels braked) on any trip, and stay there until reset.
*/

#include "corner_balance_task.h"

#include <math.h>
#include <stdbool.h>
#include <stdio.h>

#include "motor.h"
#include "pin.h"
#include "corner_balance_control.h"
#include "balance_storage.h"
#include "cube_mode.h"
#include "battery_monitor.h"
#include "imu/corner_tilt.h"
#include "imu/orientation_task.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

static const char *TAG = "CORNER";

#define CORNER_TASK_STACK_SIZE      4096
#define CORNER_TASK_PRIORITY        6       // above orientation_task's 5
#define CORNER_CONTROL_PERIOD_MS    5       // 200 Hz, matches the design rate

_Static_assert(pdMS_TO_TICKS(CORNER_CONTROL_PERIOD_MS) >= 1,
               "FreeRTOS tick too slow for the control period - raise CONFIG_FREERTOS_HZ");

// ---------------- Auto-arm ----------------
// Balancing on a corner is a two-handed job: the operator holds the cube, so
// they cannot also drive the app. As on the edge, the task asks for CORNER
// mode itself once the attitude estimate is trustworthy. The engage gate still
// decides when a wheel actually spins, and an IDLE command from the app always
// wins afterwards - auto-arm never fights the operator.
//
// Gated on orientation_task_is_acquired() because during acquisition the fused
// attitude SWEEPS from identity to the truth and passes through poses the cube
// never held.
#define CORNER_AUTO_ARM             1

// ---------------- Which corner ----------------
// The cube has 8 corners and they are indistinguishable by eye, so insisting on
// the one the reference happened to be captured on is a trap: hold it on a
// neighbouring corner and the tilt reads ~70 deg (the angle between two body
// diagonals) and it can never engage. That is exactly what happened on the
// first attempt, 2026-09-28: tilt = 67.5 deg with the cube standing perfectly
// well on a corner.
//
// So if the cube is being held still on SOME corner that is nowhere near the
// stored reference, adopt that corner instead and save it. Nothing in the
// controller cares which one it is - corner_tilt_frame_build re-derives the
// per-wheel signs so the model's gain applies unchanged (see
// corner_balance_control.h). What IS still measured, not assumed, is the
// balance direction itself: it comes from where the operator holds the cube
// steady, which is the same thing CUBLI_MODE_CORNER_ROCK captures.
//
// The threshold is far larger than any plausible hand-hold error (a few
// degrees) and far smaller than the gap to another corner (70 deg), so it can
// never be tripped by sloppy placement on the right corner.
#define CORNER_REF_SWITCH_RAD       0.35f   // 20 deg: a different corner

// Capture gates, the same three CUBLI_MODE_CORNER_ROCK uses:
//   still  - magnitude of the low-passed gyro VECTOR (filter first, THEN take
//            the magnitude: the magnitude of noise never averages to zero, and
//            low-passing |gyro| converges to the noise floor instead)
//   span   - the up-vector must not drift across the window; a rate gate alone
//            cannot see a slow slide
//   corner - the pose must actually be a corner, so a cube set down on a face
//            or an edge is never stored as a balance point
#define CORNER_CAPTURE_STILL_RAD_S  0.05f
#define CORNER_CAPTURE_STILL_ALPHA  0.05f   // ~0.1 s settle at 200 Hz
#define CORNER_CAPTURE_SPAN_RAD     0.017f  // ~1 deg across the window
#define CORNER_CAPTURE_CYCLES       200     // ~1 s held still

// ---------------- Measuring the balance point ----------------
// Capture a fresh point every boot rather than trusting a stored one. It costs
// one second of holding the cube on its corner at the start of a session, and it
// removes the whole class of failure above: nothing accumulates, and the point
// always comes from this session's geometry. Set to 0 to reuse the stored point.
#define CORNER_FORCE_RECAPTURE      1

// Re-measure mid-session when the operator is plainly stuck: on a corner, held
// still, well outside the engage window, for several seconds. Deliberately
// conservative - an earlier version used 1 s and >1.2 deg and fired on every
// attempt, overwriting a good point with a hand-hold each time (2026-09-28).
#define CORNER_STUCK_RAD            0.044f  // 2.5 deg: far outside the window
#define CORNER_STUCK_CYCLES         1000    // ~5 s of being stuck

// ---------------- Engage gate ----------------
// Wider than the edge's 0.010 rad, for a reason that cuts both ways: a cube on
// a corner does not rest in a contact band the way it does on an edge, so the
// operator is holding it by hand and cannot place it as precisely. 0.020 rad
// (1.15 deg) is reachable by hand and still inside the controller's linear
// range - the command rails at |K[0][0]|*theta = 314, i.e. 0.0224 rad.
//
// Leaky rather than all-or-nothing: requiring N CONSECUTIVE samples inside the
// window means one noise spike restarts the count, which is the trap the edge
// CAPTURE gate fell into. Backing off by LEAK still demands the cube be
// genuinely centred (hits must outnumber misses 4:1) without letting a single
// sample veto it.
// 2.3 deg. The window can be generous because the run starts with the target AT
// the hold (see the engage trim below), so the loop never begins with a tilt
// error however far the hold is from the stored point.
#define CORNER_ENGAGE_RAD           0.040f
#define CORNER_ENGAGE_CYCLES        40      // ~200 ms held steady before arming
#define CORNER_ENGAGE_LEAK          4

// ---------------- Engage-time trim ----------------
// The single change that turned the edge build from 3-second runs into a
// 30-minute hold. An LQR has no integrator, so any error in the reference
// parks the wheels at a steady speed and eventually saturates them. The stored
// corner reference is good to a degree or so at best - on 2026-09-21 it came
// out 6.1 deg off the ideal body diagonal, which may be a poor hand-hold - and
// 0.02 rad of reference error alone commands full wheel speed.
//
// But the cube reports the right answer every time it engages: to pass the gate
// it must sit near the stored point, and wherever the operator is holding it
// steady IS where it is being balanced. So the run's reference is a low-passed
// average of theta over the engage window, captured at the moment the loop
// arms, and clamped to the window it was measured in.
// RESTORED 2026-10-03. The run engages with the target set to where the operator
// is holding the cube, so theta starts near zero and the wheels ramp up gently.
// The unloader then walks the target to true balance from the measured torque,
// which is the mechanism that actually earned the 23 s, 35 s and 44 s runs.
//
// It was briefly removed in favour of engaging directly at the stored point, and
// that was a mistake with a clear signature: engage offsets were good (0.3-0.8
// deg) yet the loop railed 62-77% of its samples from the first cycle and runs
// collapsed to 2-4 s, because a 1 deg error commands 200+ rad/s instantly at a
// gain of 14000. The good runs all railed 1-7%.
//
// What genuinely did harm was SLEWING the target from the hold to the stored
// point afterwards - slowly (1.5 s) it held the cube off balance and wound the
// wheels up; quickly (0.5 s) it railed them outright. There is no slew now: the
// target starts at the hold and only the unloader moves it.
#define CORNER_ENGAGE_TRIM_ALPHA    0.05f   // ~0.1 s settle at 200 Hz

// ...and then walk it back to the stored balance point. Catching the cube where
// the operator holds it avoids a jolt, but a hand-hold is NOT balance on a
// corner - the stored (and learned) point is a far better estimate, and leaving
// the target on the hand-hold is what made every run a fresh roll of the dice.
// So the target slews from the hold to the stored point with a ~1.5 s time
// constant: slow enough that the wheels can follow it, fast enough to be there
// long before the momentum budget runs out.

// ---------------- Wheel unloading ----------------
// Left OFF, as on the edge. There, leaking the parked wheel speed back into
// the trim looked sound on paper (+0.2/s against a 1.9/s stable margin) and
// killed three runs in a row with an exponential wheel runaway the linear
// model does not predict - the suspected cause being that inside the rounded
// edge's contact patch the wheel-to-body coupling largely vanishes. A corner
// is a point contact, so that specific mechanism should be much weaker here
// and this may well work - but it must be earned the same way: reproduce the
// parked-wheel state, step the trim MANUALLY, watch the wheels respond, and
// only then close this loop slowly.
// ENABLED 2026-09-28 on the evidence of the first vertex run
// (log.cubli_firmware.20260928213837.txt). That run balanced 6.2 s, held under
// 2 deg for 5.95 s, railed its commands only 7% of the time, and died purely of
// wind-up: the wheels ramped in straight lines (+37, -13, -24 rad/s^2) to 272 of
// 314 rad/s. Fitting the ramp gives a balance-point error of 0.19 deg - about as
// good as a hand-hold gets - and even that saturates the wheels in 8.5 s. On a
// corner there is no contact patch to absorb it, so wind-up is the binding
// limit and this loop is the only thing that removes it.
//
// Sign: the wheels ramp positive along a tilt axis when the cube is held past
// true balance on that axis (gravity is pulling that way and the wheels are
// fighting it), which means the regulation target is too far along it. So the
// trim moves AGAINST the parked wheel combination - the minus below.
//
// Gain: this is integral action, so trim and wheel speed form a second-order
// loop with natural frequency sqrt(g*a21/k). At g = 4.4e-5 rad per (rad/s) per
// second that is ~0.8 rad/s, a period near 8 s: slow enough to stay clear of
// the 2 rad/s fast loop, fast enough to correct 0.19 deg of error in 1.5-3 s -
// well inside the 8.5 s saturation budget.
// REBUILT 2026-09-28 after the first enabled run (log ...214328): the trim moved
// the right way but far too slowly to matter. That run's hand-hold was 0.55 deg
// off (vs 0.19 the run before) and saturation time scales as 1/error, so the
// whole budget was ~2.9 s while the trim needed several seconds.
//
// The structural fault was the signal. Integrating WHEEL SPEED makes trim and
// speed a second-order loop - slow, and oscillatory by nature. But the plant
// hands over the reference error algebraically:
//
//     error_a = (k/a21) * (P * omega_dot)_a ,   omega_dot = (u - omega)/T
//
// omega_dot needs no differentiation - it is the driver's own speed-loop
// relation, with u a command and omega already filtered. Integrating THAT makes
// the loop first order: trim_dot = -g*error drives trim -> the true balance
// point exponentially with time constant 1/g, no oscillation.
//
// g = 1/s puts that at ~1 s: fast enough for the ~3 s budget a 0.55 deg hold
// leaves, and still half the ~2 rad/s bandwidth of the loop actually doing the
// balancing. The error estimate is low-passed so the trim responds to SUSTAINED
// torque (a real reference error) and not to the transient of a disturbance
// recovery.
#define CORNER_UNLOAD_ENABLE        1
#define CORNER_UNLOAD_GAIN          1.0f    // 1/s: trim time constant ~1 s
#define CORNER_UNLOAD_ERR_ALPHA     0.02f   // ~0.25 s on the error estimate
// 2.6 deg. Raised from 2.0 because run ...214939 pinned the trim at the old
// clamp: the captured hand-hold can genuinely be 1-2 deg from true balance, and
// a trim that runs out of room stops correcting. Still inside the 3.2 deg the
// wheels can hold statically, so the target can never be somewhere the cube
// physically cannot be held.
#define CORNER_TRIM_MAX_RAD         0.045f

// ---------------- Learning the balance point ----------------
// The converged trim IS a measurement of where true balance lies. The 23 s run
// (log ...215019) ended with the trim at +1.23 deg from the captured point,
// having started at +0.15 - so the hand-hold it engaged on was over a degree
// out, and the loop spent the run discovering that. Throwing it away at the end
// means the next attempt starts from another hand-hold and rediscovers it.
//
// So once a run has clearly settled, rotate the stored reference by the trim and
// save it. The next engage then starts AT true balance, the engage window is
// centred on it, and the trim has almost nothing left to do - which is the whole
// reason the good runs are good.
//
// Gated on a run that actually worked: several seconds ACTIVE, the trim inside
// its clamp, and the trim no longer moving. A diverging run must never write its
// flailing trim into flash. Saved once per run.
// DISABLED 2026-10-03. Persisting the trim was a slow poison. Across one
// session the stored point walked:
//   (-0.5155 0.5921 0.6195) -> (-0.5596 0.6095 0.5616) -> (-0.5580 0.6169 0.5550)
//   -> (-0.5818 0.5561 0.5935) -> (-0.5898 0.5472 0.5939) -> (-0.5952 0.6069 0.5267)
// several degrees apart, ending 3.5 deg off the ideal body diagonal - and the
// 23/35/44 s runs all happened while the reference was still near its originally
// MEASURED value. Fractional folding slowed the walk but did not stop it,
// because the trim absorbs every sustained disturbance (cable pull, wheel drag)
// and those do not average to zero over a few seconds.
//
// What would make it safe is a physical prior: the balance direction cannot be
// far from the body diagonal, because the centre of mass is near the geometric
// centre (the edge build's equivalent offset was 1.9 deg). Clamp any learned
// point to within ~2.5 deg of the ideal diagonal and the walk cannot run away.
// Until that is written and tested, measure the point fresh instead.
#define CORNER_LEARN_ENABLE         0
#define CORNER_LEARN_MIN_ACTIVE_S   2.0f
#define CORNER_LEARN_MAX_TILT_RAD   0.026f  // 1.5 deg: balancing well right now
// Fold in only a FRACTION of the trim, every few seconds, and cap how far one
// run may move the point.
//
// Folding the whole trim every 3 s made the stored point a random walk: the 44.8 s
// run (log ...221857) folded 13 times with values wandering +/-0.5 deg and
// flipping sign, moving the point ~1.3 deg in one run - after which the next runs
// engaged "at the stored point" while it sat a degree off true balance, and died
// in 2.5-2.8 s railing 24-58%.
//
// The trim does not sit still because it absorbs every sustained disturbance, not
// just geometry - at 0.03 N m of budget a USB cable pulling 0.05 N at 7 cm is
// ~0.2 deg of apparent error, and it changes as the cube moves. A persistent
// geometric error still converges geometrically under fractional folding, while
// zero-mean disturbances average out instead of accumulating.
#define CORNER_LEARN_PERIOD_S       5.0f
#define CORNER_LEARN_FRACTION       0.4f    // fold 40% of the trim each time
#define CORNER_LEARN_MAX_PER_RUN    0.010f  // 0.6 deg: one run cannot walk it far
#define CORNER_LEARN_MIN_MOVE_RAD   0.005f  // 0.3 deg: do not rewrite flash for noise

// Plant constants the error estimate needs, from corner_balance_model.m. They
// are properties of the cube, not tuning knobs: change them only alongside the
// gain in corner_balance_control.c.
#define CORNER_PLANT_K              0.004291f   // I2/J about the vertex
#define CORNER_PLANT_A21            60.94f      // m*g*l/J
#define CORNER_PLANT_T              0.572f      // wheel speed-loop lag

// ---------------- Trips ----------------
// Tilt cutoff is far tighter than the edge's 20 deg: the recovery envelope is
// 2.5 deg and the static hold limit 3.2 deg, so past ~10 deg the cube is
// unrecoverable and the only useful thing left to do is brake.
#define CORNER_TILT_CUTOFF_RAD      0.175f  // ~10 deg
// The wheels actually reach ~328-330 rad/s (two runs on 2026-10-03 tripped at
// 1.05x = 330 while merely saturated), so w_max = 314 is conservative. Trip at
// 1.15x so this catches a genuine runaway and not normal saturation.
#define CORNER_WHEEL_TRIP_RAD_S     (CORNER_WHEEL_OMEGA_MAX * 1.15f)
// Yaw is not a controlled state: gravity does not act on it, so it is a pure
// integrator rather than an unstable mode, and the wheel-speed terms in Q are
// what bound it. This trip exists because that bound is indirect - if the cube
// is spinning fast on its point, something is wrong and the estimate is no
// longer trustworthy.
#define CORNER_YAW_TRIP_RAD_S       5.0f
#define CORNER_BATTERY_MIN_V        13.2f   // 4S at 3.3 V/cell
#define CORNER_IMU_STALE_CYCLES     20      // identical gyro this many cycles

// ---------------- Clearing a fault ----------------
// The edge task latches FAULT until the board is reset, and the reasoning stands:
// a controller that re-arms itself while the cube is being handled is how people
// get hurt. But on a corner a run ends every 3-45 s, so that rule costs a power
// cycle per attempt - most of the bench time, and the reason every log file holds
// exactly one run.
//
// The compromise keeps the property that matters. The fault clears only once the
// cube has been PUT DOWN - not on a corner, and still - for two seconds. That is
// an unambiguous operator action, and arming still requires the full engage gate
// afterwards (held within 1.2 deg of the balance point for 200 ms), so clearing a
// fault can never by itself spin a wheel.
//
// Set to 0 to restore reset-only behaviour.
#define CORNER_FAULT_AUTOCLEAR      1
#define CORNER_FAULT_CLEAR_CYCLES   400     // ~2 s put down and still

// ---------------- Signal conditioning ----------------
// One encoder count at 200 Hz is ~6.3 rad/s, so the raw speed readout is
// coarsely quantised - smooth it before it reaches the gain.
#define CORNER_ENC_COUNTS_PER_REV   200.0f
#define CORNER_OMEGA_FILTER_ALPHA   0.3f

// The tilt rates are low-passed for the reason the edge build discovered the
// hard way: raw gyro carries +/-0.12-0.15 rad/s of motor-vibration hash even
// with the wheels stopped, while the command rails at |theta_dot| =
// w_max/|K| ~ 0.17 rad/s. Unfiltered, the loop is a relay slamming rail to
// rail on noise alone, and its own torque reversals feed the vibration it is
// reacting to. alpha = 0.2 at 200 Hz is fc ~ 7 Hz and cut the noise to 0.33x
// while moving the closed-loop spectral radius by 0.0005.
#define CORNER_RATE_FILTER_ALPHA    0.2f

// ---------------- Logging ----------------
// Decimated on purpose: printf blocks on the UART and a stalled control loop
// means the cube falls. Drop the divisor for a parameter-identification run
// and check control timing still holds.
// Data only while the loop is ACTIVE. Every offline fit uses those rows and none
// of the others, so streaming during IDLE and CAPTURE only buried the messages
// the operator actually needs to read while placing the cube. Set
// CORNER_LOG_ALL_STATES to 1 if a state transition itself ever needs inspecting.
#define CORNER_LOG_CSV              1
#define CORNER_LOG_ALL_STATES       0
#define CORNER_LOG_DECIMATION       10      // 200 Hz / 10 = 20 Hz

static const motor_pins_t s_pins[3] = {
    { MOTOR_X_PWM_PIN, MOTOR_X_DIR_PIN, MOTOR_X_START_PIN,
      MOTOR_X_ENC_A_PIN, MOTOR_X_ENC_B_PIN, LEDC_CHANNEL_0 },
    { MOTOR_Y_PWM_PIN, MOTOR_Y_DIR_PIN, MOTOR_Y_START_PIN,
      MOTOR_Y_ENC_A_PIN, MOTOR_Y_ENC_B_PIN, LEDC_CHANNEL_1 },
    { MOTOR_Z_PWM_PIN, MOTOR_Z_DIR_PIN, MOTOR_Z_START_PIN,
      MOTOR_Z_ENC_A_PIN, MOTOR_Z_ENC_B_PIN, LEDC_CHANNEL_2 },
};

static motor_t              s_motors[3];
static corner_state_t       s_state = CORNER_STATE_CAPTURE;
static corner_fault_t       s_fault = CORNER_FAULT_NONE;
static corner_tilt_frame_t  s_frame;
static float                s_omega_filtered[3];
static float                s_rate_filtered[2];
static bool                 s_dir_cw[3] = { true, true, true };
static float                s_run_trim[2];      // engage-time trim, 0 while IDLE

static SemaphoreHandle_t    s_telemetry_mutex;
static corner_telemetry_t   s_telemetry;

static vec3f_t corner_unit(vec3f_t v)
{
    const float n = sqrtf(v.x * v.x + v.y * v.y + v.z * v.z);
    if (n < 1e-9f)
    {
        return v;
    }
    return (vec3f_t){ v.x / n, v.y / n, v.z / n };
}

// Wheel speed from the counts accumulated since the last cycle, in SIGNED
// wheel coordinates.
//
// Two sign steps, and both matter. First the encoder is NEGATED: dir_cw = 1
// produces negative counts on all three wheels (characterisation, reconfirmed
// 2026-09-21), and on the edge that missing negation flipped the wheel-speed
// feedback and turned a stable loop (max|z| 0.9905) into a slowly unstable one
// (1.0115) - the wandering oscillation that ended every early run. Then
// wheel_sign puts it in the model's frame, where up is (+,+,+).
static void corner_measure_omega(float dt_s, float out[3])
{
    for (int w = 0; w < 3; w++)
    {
        const int32_t delta = motor_get_pulses(&s_motors[w]);
        motor_clear_pulses(&s_motors[w]);

        if (dt_s > 0.0f)
        {
            const float raw = -((float)delta / CORNER_ENC_COUNTS_PER_REV) *
                              2.0f * (float)M_PI / dt_s;
            s_omega_filtered[w] += CORNER_OMEGA_FILTER_ALPHA *
                                   (raw - s_omega_filtered[w]);
        }
        out[w] = s_omega_filtered[w] * s_frame.wheel_sign[w];
    }
}

// Brake AND drop the interlock: any path that gives up on balancing must leave
// the wheels physically unable to spin, not merely commanded to zero.
static void corner_brake(void)
{
    for (int w = 0; w < 3; w++)
    {
        motor_stop(&s_motors[w]);
    }
    motor_set_armed(false);
}

static void corner_trip(corner_fault_t fault, const char *why)
{
    corner_brake();
    s_state = CORNER_STATE_FAULT;
    s_fault = fault;
    ESP_LOGE(TAG, "FAULT: %s - wheels braked, reset to clear.", why);
}

// Drive all three motors. The command comes in signed coordinates, so it is
// multiplied by wheel_sign to get the physical direction for this corner.
static void corner_actuate(const corner_command_t *cmd, float effort_out[3])
{
    for (int w = 0; w < 3; w++)
    {
        const float phys = cmd->omega_cmd[w] * s_frame.wheel_sign[w];

        float omega, effort;
        bool dir_cw, stopped;
        corner_map_speed(phys, s_dir_cw[w], &omega, &effort, &dir_cw, &stopped);
        (void)omega;
        s_dir_cw[w] = dir_cw;

        if (stopped)
        {
            motor_set_speed(&s_motors[w], 255);   // inverted duty: stopped
            effort_out[w] = 0.0f;
            continue;
        }
        motor_set_direction(&s_motors[w], dir_cw);
        // motor_set_speed is inverted: 0 = full, 255 = stopped.
        motor_set_speed(&s_motors[w], 255 - (int)((effort * 255.0f) / 100.0f));
        effort_out[w] = effort;
    }
}

static void corner_task_fn(void *arg)
{
    int64_t last_us = esp_timer_get_time();
    int64_t start_us = last_us;
    int64_t last_log_us = last_us;
    int     engage_count = 0;
    int     stale_count = 0;
    int     log_div = 0;
    float   engage_ema[2] = { 0.0f, 0.0f };
    vec3f_t prev_gyro = { 0 };
    vec3f_t cap_sum = { 0 };          // CAPTURE: accumulated up-vectors
    vec3f_t cap_first = { 0 };        // ...and the first, for the drift gate
    vec3f_t gyro_lp = { 1.0f, 0.0f, 0.0f };   // starts "moving" until it settles
    int     cap_count = 0;
    float   err_lp[2] = { 0.0f, 0.0f };      // low-passed reference-error estimate
#if CORNER_LEARN_ENABLE
    int64_t active_since_us = 0;              // when this ACTIVE run engaged
    int64_t last_learn_us = 0;                // last time the point was saved
#endif
    int     fault_clear_count = 0;            // cycles put down since the fault
    int     stuck_count = 0;                  // cycles held still but unable to engage
#if CORNER_LEARN_ENABLE
    float   learned_total[2] = { 0.0f, 0.0f }; // how far this run has moved it
#endif

    if (s_state == CORNER_STATE_CAPTURE)
    {
        ESP_LOGW(TAG, "No stored balance point - hold the cube balanced and still "
                      "on any corner to measure one.");
    }
    else
    {
        ESP_LOGI(TAG, "IDLE - hold the cube on its corner near balance to engage.");
        ESP_LOGI(TAG, "  reference up = (%+.4f %+.4f %+.4f), wheel signs %+.0f %+.0f %+.0f",
                 (double)s_frame.zp.x, (double)s_frame.zp.y, (double)s_frame.zp.z,
                 (double)s_frame.wheel_sign[0], (double)s_frame.wheel_sign[1],
                 (double)s_frame.wheel_sign[2]);
    }

#if CORNER_LOG_CSV
    // trim1/trim2 are APPENDED so anything parsing by column index keeps working.
    printf("QCSV,t_s,state,th1,th2,r1,r2,w1,w2,w3,u1,u2,u3,tilt,trim1,trim2\n");
#endif

    TickType_t next_wake = xTaskGetTickCount();
    const TickType_t period_ticks = pdMS_TO_TICKS(CORNER_CONTROL_PERIOD_MS);

#if CORNER_AUTO_ARM
    bool auto_arm_done = false;
#endif

    while (1)
    {
        vTaskDelayUntil(&next_wake, period_ticks);

#if CORNER_AUTO_ARM
        if (!auto_arm_done && orientation_task_is_acquired())
        {
            auto_arm_done = true;
            if (cube_mode_get() == CUBE_MODE_IDLE)
            {
                cube_mode_set(CUBE_MODE_CORNER);
                ESP_LOGW(TAG, "AUTO-ARM: CORNER requested - hold the cube on its "
                              "corner near balance to engage.");
            }
        }
#endif

        imu_telemetry_t imu;
        orientation_task_get_latest(&imu);

        const int64_t now_us = esp_timer_get_time();
        const float   dt_s   = (float)(now_us - last_us) / 1000000.0f;
        last_us = now_us;

        const vec3f_t up = corner_tilt_up_from_quat(imu.quaternion);
        const corner_tilt_t tilt =
            corner_tilt_compute(&s_frame, up, imu.angular_velocity_rads);

        // Tilt about the run's reference, and low-passed rates for the gain.
        float theta[2];
        for (int a = 0; a < 2; a++)
        {
            theta[a] = tilt.theta[a] - s_run_trim[a];
            s_rate_filtered[a] += CORNER_RATE_FILTER_ALPHA *
                                  (tilt.theta_dot[a] - s_rate_filtered[a]);
        }
        const float tilt_from_ref = sqrtf(theta[0] * theta[0] + theta[1] * theta[1]);

        float omega[3];
        corner_measure_omega(dt_s, omega);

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

        float omega_cmd[3] = { 0 };
        float effort[3]    = { 0 };

        // Stillness, shared by CAPTURE and IDLE. Filter the gyro VECTOR and
        // then take its magnitude: the magnitude of noise never averages to
        // zero, so low-passing |gyro| converges to the noise floor instead of
        // to zero and "still" could never be satisfied.
        gyro_lp.x += CORNER_CAPTURE_STILL_ALPHA * (imu.angular_velocity_rads.x - gyro_lp.x);
        gyro_lp.y += CORNER_CAPTURE_STILL_ALPHA * (imu.angular_velocity_rads.y - gyro_lp.y);
        gyro_lp.z += CORNER_CAPTURE_STILL_ALPHA * (imu.angular_velocity_rads.z - gyro_lp.z);
        const float still = sqrtf(gyro_lp.x * gyro_lp.x + gyro_lp.y * gyro_lp.y +
                                  gyro_lp.z * gyro_lp.z);
        const bool is_still = still < CORNER_CAPTURE_STILL_RAD_S;

        switch (s_state)
        {
        case CORNER_STATE_CAPTURE:
        {
            corner_brake();

            const vec3f_t up_n = corner_unit(up);
            if (cap_count == 0)
            {
                cap_first = up_n;
            }
            const float span = acosf(fminf(1.0f, up_n.x * cap_first.x +
                                                 up_n.y * cap_first.y +
                                                 up_n.z * cap_first.z));
            const bool on_corner = corner_tilt_is_corner_pose(up_n);

            if (is_still && span < CORNER_CAPTURE_SPAN_RAD && on_corner &&
                orientation_task_is_acquired())
            {
                cap_sum.x += up_n.x; cap_sum.y += up_n.y; cap_sum.z += up_n.z;
                cap_count++;
            }
            else
            {
                cap_sum = (vec3f_t){ 0 };
                cap_count = 0;
            }

            if ((now_us - last_log_us) > 500000)
            {
                last_log_us = now_us;
                float pc[3];
                corner_tilt_pose_cosines(up_n, pc);
                ESP_LOGI(TAG, "CAPTURE  %d/%d  pose=%s (%.2f %.2f %.2f, want ~0.58 each)"
                              "  rate=%.3f  drift=%.2f deg%s",
                         cap_count, CORNER_CAPTURE_CYCLES,
                         corner_tilt_pose_name(up_n),
                         (double)pc[0], (double)pc[1], (double)pc[2],
                         (double)still, (double)(span * 180.0f / (float)M_PI),
                         on_corner ? "" : "   <- not a corner yet");
            }

            if (cap_count >= CORNER_CAPTURE_CYCLES)
            {
                const vec3f_t ref = corner_unit(cap_sum);
                if (corner_tilt_frame_build(ref, &s_frame))
                {
                    balance_corner_ref_save(ref);
                    ESP_LOGW(TAG, "Balance point captured: up = (%+.4f %+.4f %+.4f), "
                                  "wheel signs %+.0f %+.0f %+.0f",
                             (double)s_frame.zp.x, (double)s_frame.zp.y,
                             (double)s_frame.zp.z, (double)s_frame.wheel_sign[0],
                             (double)s_frame.wheel_sign[1], (double)s_frame.wheel_sign[2]);
                    s_state = CORNER_STATE_IDLE;
                    ESP_LOGI(TAG, "IDLE - hold it near that point to engage.");
                }
                cap_sum = (vec3f_t){ 0 };
                cap_count = 0;
            }
            break;
        }

        case CORNER_STATE_IDLE:
            corner_brake();

            // Re-measure ONLY on a genuinely different corner (~70 deg away).
            //
            // There used to be a second trigger here: held still for a second
            // anywhere outside the engage window. It wrecked the evening of
            // 2026-09-28. The operator is always holding the cube a degree or so
            // off, so it fired on EVERY attempt - twice from just 1.7 and 3.3 deg
            // - overwriting the stored balance point with a fresh hand-hold each
            // time. Nothing could accumulate, and once learning was added it was
            // erased before it could ever be used. A stored point that is a
            // couple of degrees out is not a reason to throw it away; it is what
            // the trim and the learning are for.
            stuck_count = (is_still && tilt_from_ref > CORNER_STUCK_RAD &&
                           corner_tilt_is_corner_pose(up)) ? stuck_count + 1 : 0;
            if (corner_tilt_is_corner_pose(up) &&
                (tilt.tilt_rad > CORNER_REF_SWITCH_RAD ||
                 stuck_count >= CORNER_STUCK_CYCLES))
            {
                stuck_count = 0;
                ESP_LOGW(TAG, "Different corner (%.1f deg from the stored point) - "
                              "measuring the balance point there.",
                         (double)(tilt.tilt_rad * 180.0f / (float)M_PI));
                cap_sum = (vec3f_t){ 0 };
                cap_count = 0;
                engage_count = 0;
                s_run_trim[0] = s_run_trim[1] = 0.0f;
                s_state = CORNER_STATE_CAPTURE;
                break;
            }

            // Nothing engages until the operator (or auto-arm) asks for it.
            // Without a CORNER command this state is a dead end, which is the
            // point: powering on never spins a wheel.
            if (cube_mode_get() != CUBE_MODE_CORNER)
            {
                engage_count = 0;
                if ((now_us - last_log_us) > 2000000)
                {
                    last_log_us = now_us;
                    ESP_LOGI(TAG, "IDLE (mode=%s, motors disarmed)  tilt=%.2f deg",
                             cube_mode_name(cube_mode_get()),
                             (double)(tilt.tilt_rad * 180.0f / (float)M_PI));
                }
                break;
            }

            if (tilt_from_ref < CORNER_ENGAGE_RAD)
            {
                // Track where the cube is actually being held while it earns
                // the engage count; this becomes the run's reference. Seeded on
                // the first hit so a stale value never has to be averaged out.
                for (int a = 0; a < 2; a++)
                {
                    engage_ema[a] = (engage_count == 0)
                        ? theta[a]
                        : engage_ema[a] + CORNER_ENGAGE_TRIM_ALPHA *
                                          (theta[a] - engage_ema[a]);
                }
                engage_count++;
            }
            else
            {
                engage_count = (engage_count > CORNER_ENGAGE_LEAK)
                               ? engage_count - CORNER_ENGAGE_LEAK : 0;
            }

            if ((now_us - last_log_us) > 500000)
            {
                last_log_us = now_us;
                float pc[3];
                corner_tilt_pose_cosines(up, pc);
                const char *pose = corner_tilt_pose_name(up);
                ESP_LOGI(TAG, "IDLE  tilt=%.2f deg (th1 %+.2f, th2 %+.2f)  engage %d/%d "
                              "(window %.2f deg)  pose=%s (%.2f %.2f %.2f)",
                         (double)(tilt_from_ref * 180.0f / (float)M_PI),
                         (double)(theta[0] * 180.0f / (float)M_PI),
                         (double)(theta[1] * 180.0f / (float)M_PI),
                         engage_count, CORNER_ENGAGE_CYCLES,
                         (double)(CORNER_ENGAGE_RAD * 180.0f / (float)M_PI),
                         pose, (double)pc[0], (double)pc[1], (double)pc[2]);
                // Say WHY it is waiting, rather than leaving the operator to
                // infer it from a tilt number that assumes a corner pose.
                if (!corner_tilt_is_corner_pose(up))
                {
                    ESP_LOGW(TAG, "  not on a corner: each of those three should be "
                                  "~0.58. On an edge one of them is ~0, on a face one "
                                  "is ~1. Stand it up on a single corner.");
                }
                else if (tilt_from_ref * 180.0f / (float)M_PI > 3.0f)
                {
                    ESP_LOGW(TAG, "  on a corner but %.1f deg from the balance point - "
                                  "hold it closer to upright, or hold still for 1 s to "
                                  "re-measure the point here.",
                             (double)(tilt_from_ref * 180.0f / (float)M_PI));
                }
            }

            if (engage_count >= CORNER_ENGAGE_CYCLES)
            {
                // From here the loop regulates about where the cube was being
                // held, not the stored point. Clamped to the engage window it
                // was measured in, so a bad sample can never move the target
                // further than the gate already allowed.
                for (int a = 0; a < 2; a++)
                {
                    // Start the run regulating about where it is being held,
                    // clamped to the window that measurement came from.
                    float tr = engage_ema[a];
                    if (tr >  CORNER_ENGAGE_RAD) tr =  CORNER_ENGAGE_RAD;
                    if (tr < -CORNER_ENGAGE_RAD) tr = -CORNER_ENGAGE_RAD;
                    s_run_trim[a] = tr;
                    s_rate_filtered[a] = 0.0f;
                    err_lp[a] = 0.0f;
                }
                ESP_LOGW(TAG, "Engaging at the hold (%+.2f %+.2f deg from the stored "
                              "point); the trim will walk it in.",
                         (double)(s_run_trim[0] * 180.0f / (float)M_PI),
                         (double)(s_run_trim[1] * 180.0f / (float)M_PI));

                for (int w = 0; w < 3; w++)
                {
                    s_omega_filtered[w] = 0.0f;
                    s_dir_cw[w] = true;
                    motor_clear_pulses(&s_motors[w]);
                }
                engage_count = 0;

                // Arm only here - the one point where the controller is
                // genuinely ready to drive. motor_start() is a no-op while
                // disarmed, so the order matters.
                motor_set_armed(true);
                for (int w = 0; w < 3; w++)
                {
                    motor_start(&s_motors[w]);
                }
#if CORNER_LEARN_ENABLE
                active_since_us = now_us;
                last_learn_us = now_us;
                learned_total[0] = learned_total[1] = 0.0f;
#endif
                s_state = CORNER_STATE_ACTIVE;
                ESP_LOGW(TAG, "ACTIVE - closed loop engaged on all three wheels.");
            }
            break;

        case CORNER_STATE_ACTIVE:
            // Checked before the safety trips so an operator stop is never
            // reported as a fault - it is a normal, expected exit.
            if (cube_mode_get() != CUBE_MODE_CORNER)
            {
                corner_brake();
                engage_count = 0;
                s_run_trim[0] = s_run_trim[1] = 0.0f;
                s_state = CORNER_STATE_IDLE;
                ESP_LOGW(TAG, "IDLE commanded - disarmed.");
                break;
            }
            if (tilt.tilt_rad > CORNER_TILT_CUTOFF_RAD)
            {
                corner_trip(CORNER_FAULT_TILT, "tilt past cutoff");
                break;
            }
            {
                bool over = false;
                for (int w = 0; w < 3; w++)
                {
                    if (fabsf(omega[w]) > CORNER_WHEEL_TRIP_RAD_S) over = true;
                }
                if (over)
                {
                    corner_trip(CORNER_FAULT_WHEEL_SPEED, "wheel overspeed");
                    break;
                }
            }
            {
                const vec3f_t g = imu.angular_velocity_rads;
                const float yaw = g.x * s_frame.zp.x + g.y * s_frame.zp.y +
                                  g.z * s_frame.zp.z;
                if (fabsf(yaw) > CORNER_YAW_TRIP_RAD_S)
                {
                    corner_trip(CORNER_FAULT_YAW, "spinning about the vertical");
                    break;
                }
            }
            if (stale_count > CORNER_IMU_STALE_CYCLES)
            {
                corner_trip(CORNER_FAULT_IMU_STALE, "IMU stopped updating");
                break;
            }
            {
                // 0.0f means "no reading yet" - don't trip on a missing sensor.
                const float vbat = battery_monitor_get_voltage();
                if (vbat > 1.0f && vbat < CORNER_BATTERY_MIN_V)
                {
                    corner_trip(CORNER_FAULT_BATTERY, "pack below cutoff");
                    break;
                }
            }

            {
                const corner_command_t cmd =
                    corner_control_step(theta, s_rate_filtered, omega, s_dir_cw);
                corner_actuate(&cmd, effort);
                for (int w = 0; w < 3; w++)
                {
                    omega_cmd[w] = cmd.omega_cmd[w];
                }

#if CORNER_UNLOAD_ENABLE
                // Reference-error trim. The sustained torque the wheels are
                // holding IS the measure of how far the regulation target sits
                // from true balance:
                //     error_a = (k/a21) * (P * omega_dot)_a,  omega_dot = (u-w)/T
                // P is the model's projection in signed wheel coordinates; its
                // null space (1,1,1) is untouched by construction, so this can
                // never chase the yaw mode - that direction makes no tilt
                // torque and leaking it would just spin the cube on its point.
                {
                    static const float P[2][3] = {
                        {  0.70711f, -0.70711f,  0.00000f },
                        {  0.40825f,  0.40825f, -0.81650f },
                    };
                    for (int a = 0; a < 2; a++)
                    {
                        float proj = 0.0f;
                        for (int w = 0; w < 3; w++)
                        {
                            proj += P[a][w] * (cmd.omega_cmd[w] - omega[w]) / CORNER_PLANT_T;
                        }
                        const float err = (CORNER_PLANT_K / CORNER_PLANT_A21) * proj;
                        err_lp[a] += CORNER_UNLOAD_ERR_ALPHA * (err - err_lp[a]);

                        // Drive the trim toward the balance point the torque
                        // implies: first order, time constant 1/gain.
                        s_run_trim[a] -= CORNER_UNLOAD_GAIN * err_lp[a] * dt_s;
                        if (s_run_trim[a] >  CORNER_TRIM_MAX_RAD) s_run_trim[a] =  CORNER_TRIM_MAX_RAD;
                        if (s_run_trim[a] < -CORNER_TRIM_MAX_RAD) s_run_trim[a] = -CORNER_TRIM_MAX_RAD;
                    }
                }
#endif

#if CORNER_LEARN_ENABLE
                // Persist the balance point this run discovered - see the note
                // by CORNER_LEARN_ENABLE. Once per run, and only from a run that
                // is demonstrably working.
                const bool learn_due =
                    (now_us - active_since_us) > (int64_t)(CORNER_LEARN_MIN_ACTIVE_S * 1e6f) &&
                    (now_us - last_learn_us) > (int64_t)(CORNER_LEARN_PERIOD_S * 1e6f) &&
                    tilt.tilt_rad < CORNER_LEARN_MAX_TILT_RAD &&
                    hypotf(s_run_trim[0], s_run_trim[1]) > CORNER_LEARN_MIN_MOVE_RAD &&
                    fabsf(s_run_trim[0]) < CORNER_TRIM_MAX_RAD * 0.98f &&
                    fabsf(s_run_trim[1]) < CORNER_TRIM_MAX_RAD * 0.98f;
                if (learn_due)
                {
                    // The balance direction is the reference rotated by the trim:
                    // for a small rotation vector p, u_b = u_ref - p x u_ref.
                    const vec3f_t xp = s_frame.xp, yp = s_frame.yp, zp = s_frame.zp;
                    // Only a fraction, and only within this run's budget.
                    float fold[2];
                    for (int a = 0; a < 2; a++)
                    {
                        fold[a] = CORNER_LEARN_FRACTION * s_run_trim[a];
                        const float room = CORNER_LEARN_MAX_PER_RUN - fabsf(learned_total[a]);
                        if (room <= 0.0f) fold[a] = 0.0f;
                        else if (fold[a] >  room) fold[a] =  room;
                        else if (fold[a] < -room) fold[a] = -room;
                    }
                    const vec3f_t p = {
                        fold[0] * xp.x + fold[1] * yp.x,
                        fold[0] * xp.y + fold[1] * yp.y,
                        fold[0] * xp.z + fold[1] * yp.z,
                    };
                    const vec3f_t up_b = corner_unit((vec3f_t){
                        zp.x - (p.y * zp.z - p.z * zp.y),
                        zp.y - (p.z * zp.x - p.x * zp.z),
                        zp.z - (p.x * zp.y - p.y * zp.x),
                    });

                    const float folded[2] = { fold[0], fold[1] };
                    if (balance_corner_ref_save(up_b) == ESP_OK &&
                        corner_tilt_frame_build(up_b, &s_frame))
                    {
                        // Only the folded part moved into the frame; the rest
                        // stays in the trim so the loop keeps working on it.
                        for (int a = 0; a < 2; a++)
                        {
                            s_run_trim[a] -= fold[a];
                            learned_total[a] += fold[a];
                        }
                        last_learn_us = now_us;
                        // Log the folded values and the new reference: across a
                        // session these lines show whether the learned point is
                        // converging or wandering, which no single run can tell.
                        ESP_LOGW(TAG, "Learned: folded (%+.2f %+.2f) deg -> up = "
                                      "(%+.4f %+.4f %+.4f)",
                                 (double)(folded[0] * 180.0f / (float)M_PI),
                                 (double)(folded[1] * 180.0f / (float)M_PI),
                                 (double)up_b.x, (double)up_b.y, (double)up_b.z);
                    }
                }
#endif
            }
            break;

        case CORNER_STATE_FAULT:
            corner_brake();
#if CORNER_FAULT_AUTOCLEAR
            // Put down and still => the operator has finished with it; allow a
            // fresh attempt without a reset.
            fault_clear_count = (is_still && !corner_tilt_is_corner_pose(up))
                                ? fault_clear_count + 1 : 0;
            if (fault_clear_count >= CORNER_FAULT_CLEAR_CYCLES)
            {
                fault_clear_count = 0;
                engage_count = 0;
                s_run_trim[0] = s_run_trim[1] = 0.0f;
                s_fault = CORNER_FAULT_NONE;
                s_state = CORNER_STATE_IDLE;
                ESP_LOGW(TAG, "Fault cleared (cube put down) - stand it on the corner "
                              "to try again. No reset needed.");
            }
            else if ((now_us - last_log_us) > 3000000)
            {
                last_log_us = now_us;
                ESP_LOGE(TAG, "FAULT - put the cube down flat and still for 2 s to clear "
                              "(or reset the board).");
            }
#endif
            break;
        }

        corner_telemetry_t status = {
            .state     = s_state,
            .fault     = s_fault,
            .tilt_rad  = tilt.tilt_rad,
        };
        for (int a = 0; a < 2; a++)
        {
            status.theta_rad[a] = theta[a];
            status.theta_dot_rad_s[a] = s_rate_filtered[a];
        }
        for (int w = 0; w < 3; w++)
        {
            status.wheel_omega_rad_s[w] = omega[w];
            status.omega_cmd_rad_s[w] = omega_cmd[w];
            status.effort_pct[w] = effort[w];
        }

        xSemaphoreTake(s_telemetry_mutex, portMAX_DELAY);
        s_telemetry = status;
        xSemaphoreGive(s_telemetry_mutex);

#if CORNER_LOG_CSV
        if ((s_state == CORNER_STATE_ACTIVE || CORNER_LOG_ALL_STATES) &&
            ++log_div >= CORNER_LOG_DECIMATION)
        {
            log_div = 0;
            printf("QCSV,%.3f,%d,%.5f,%.5f,%.4f,%.4f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.5f,"
                   "%.5f,%.5f\n",
                   (double)((float)(now_us - start_us) / 1000000.0f), (int)s_state,
                   (double)theta[0], (double)theta[1],
                   (double)s_rate_filtered[0], (double)s_rate_filtered[1],
                   (double)omega[0], (double)omega[1], (double)omega[2],
                   (double)omega_cmd[0], (double)omega_cmd[1], (double)omega_cmd[2],
                   (double)tilt.tilt_rad,
                   (double)s_run_trim[0], (double)s_run_trim[1]);
        }
#endif
    }
}

esp_err_t corner_balance_task_start(void)
{
    s_telemetry_mutex = xSemaphoreCreateMutex();
    if (s_telemetry_mutex == NULL)
    {
        ESP_LOGE(TAG, "Failed to create telemetry mutex.");
        return ESP_ERR_NO_MEM;
    }

    for (int w = 0; w < 3; w++)
    {
        motor_init(&s_motors[w], &s_pins[w]);
    }
    corner_brake();   // start braked and disarmed, engage only from IDLE

    // Seed a usable frame on the ideal diagonal so the tilt maths is defined
    // while CAPTURE is still running (nothing is driven in that state, but the
    // telemetry and the pose checks read it every cycle).
    corner_tilt_frame_build((vec3f_t){ 0.5774f, 0.5774f, 0.5774f }, &s_frame);

    // The stored reference decides whether this task can run at all. Building
    // the frame from it also re-derives the per-corner wheel signs from the
    // axes currently in corner_tilt.h, so changing those never needs a
    // re-capture.
    // A stored reference is reused when the cube is on that same corner; on any
    // other corner, or with nothing stored, the balance point is measured where
    // the operator actually holds it (CORNER_STATE_CAPTURE).
#if CORNER_FORCE_RECAPTURE
    // Always measure the point fresh - see CORNER_FORCE_RECAPTURE.
    if (false)
#else
    vec3f_t up_ref;
    if (balance_corner_ref_load(&up_ref) == ESP_OK &&
        corner_tilt_frame_build(up_ref, &s_frame))
#endif
    {
        s_state = CORNER_STATE_IDLE;
    }
    else
    {
        s_state = CORNER_STATE_CAPTURE;
    }

    BaseType_t ok = xTaskCreate(corner_task_fn, "corner_balance",
                                CORNER_TASK_STACK_SIZE, NULL,
                                CORNER_TASK_PRIORITY, NULL);
    if (ok != pdPASS)
    {
        ESP_LOGE(TAG, "Failed to create corner balance task.");
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

void corner_balance_task_get_telemetry(corner_telemetry_t *out)
{
    if (s_telemetry_mutex == NULL)
    {
        *out = (corner_telemetry_t){ 0 };
        return;
    }
    xSemaphoreTake(s_telemetry_mutex, portMAX_DELAY);
    *out = s_telemetry;
    xSemaphoreGive(s_telemetry_mutex);
}
