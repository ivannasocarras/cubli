/*
Wheel axis test: the runtime around wheel_axis_edge.c. Waits for the cube to be
sitting still somewhere it can rotate freely about one known axis, kicks the
wheel the plan asks for, reads the body's reaction on the gyro, and repeats
until every wheel's spin axis is found and confirmed.

Paced deliberately slowly: one instruction at a time, a five second countdown,
and nothing happens until the cube is still. See wheel_axis_test.h.
*/

#include "wheel_axis_test.h"

#include <math.h>
#include <stdio.h>

#include "motor.h"
#include "pin.h"
#include "orientation_task.h"
#include "corner_tilt.h"
#include "wheel_axis_edge.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "WHEEL_AXIS";

#define WA_PERIOD_MS        5                       // 200 Hz while kicking
#define WA_HZ               (1000 / WA_PERIOD_MS)
#define WA_PRE_MS           500                     // recorded before the step
#define WA_POST_MS          500                     // recorded after it
#define WA_PRE_N            (WA_PRE_MS / WA_PERIOD_MS)
#define WA_POST_N           (WA_POST_MS / WA_PERIOD_MS)
#define WA_N                (WA_PRE_N + WA_POST_N)

// 60% effort ~ 203 rad/s target. On a turntable that turns the cube by ~0.5
// rad/s within the analysis window - ten times the detection threshold. Only
// half a second of drive, then the brake.
#define WA_EFFORT_PCT       60
#define WA_DUTY_STOPPED     255

// Waiting for a stance: 50 Hz. "Still" means the low-passed gyro VECTOR
// (filter first, then magnitude - see corner_rock_test.c) is below this.
#define WA_WAIT_PERIOD_MS   20
#define WA_STILL_RAD_S      0.05f
#define WA_STILL_ALPHA      0.2f
#define WA_STILL_N          25                      // 0.5 s of stillness
#define WA_COUNTDOWN_S      5
#define WA_AFTER_KICK_MS    3000
#define WA_SPIN_HINT_S      15                      // still coasting? say so

#define WA_ENC_COUNTS_PER_REV 200.0f

// All three axes are initialised even though one is driven at a time - see
// swing_step.c: an uninitialised START pin can float to "brake released", and
// the arm interlock only brakes motors that have been through motor_init().
static const motor_pins_t s_pins[3] = {
    { MOTOR_X_PWM_PIN, MOTOR_X_DIR_PIN, MOTOR_X_START_PIN,
      MOTOR_X_ENC_A_PIN, MOTOR_X_ENC_B_PIN, LEDC_CHANNEL_0 },
    { MOTOR_Y_PWM_PIN, MOTOR_Y_DIR_PIN, MOTOR_Y_START_PIN,
      MOTOR_Y_ENC_A_PIN, MOTOR_Y_ENC_B_PIN, LEDC_CHANNEL_1 },
    { MOTOR_Z_PWM_PIN, MOTOR_Z_DIR_PIN, MOTOR_Z_START_PIN,
      MOTOR_Z_ENC_A_PIN, MOTOR_Z_ENC_B_PIN, LEDC_CHANNEL_2 },
};
static motor_t s_motors[3];

static float s_t[WA_N];
static float s_g[WA_N][3];
static float s_om[WA_N];

static const char WHEEL[] = "XYZ";
static const char AXIS[]  = "xyz";

static void rule(void)
{
    printf("\n------------------------------------------------------------\n");
}

static void say(const char *l)
{
    printf("   %s\n", l);
}

static float vlen(vec3f_t v)
{
    return sqrtf(v.x * v.x + v.y * v.y + v.z * v.z);
}

// Wheel speed since the last call, NEGATED like balance_task.c so a positive
// command reads positive (the encoder counts opposite to dir_cw).
static float measure_omega(motor_t *m, float dt)
{
    const int32_t c = motor_get_pulses(m);
    motor_clear_pulses(m);
    return -((float)c / WA_ENC_COUNTS_PER_REV) * 2.0f * (float)M_PI / dt;
}

// Recognise the stance: flat on a turntable, or balanced on an edge.
static int stance_of(vec3f_t up, wa_stance_t *stance)
{
    int d = wa_face_dir(up);
    if (d >= 0)
    {
        *stance = WA_STANCE_FACE;
        return d;
    }
    d = wa_edge_dir(up);
    if (d >= 0)
    {
        *stance = WA_STANCE_EDGE;
        return d;
    }
    return -1;
}

// Watches until the cube sits still in a usable orientation. Returns the free
// axis, and fills in the stance and what to kick.
static int wait_for_stance(wa_plan_t *plan, wa_request_t *req, wa_stance_t *stance)
{
    vec3f_t g_lp = { 1.0f, 0.0f, 0.0f };
    int still_n = 0;
    int64_t last_status_us = 0;
    const int64_t begin_us = esp_timer_get_time();
    bool spin_hinted = false;
    TickType_t wake = xTaskGetTickCount();

    while (1)
    {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(WA_WAIT_PERIOD_MS));

        imu_telemetry_t imu;
        orientation_task_get_latest(&imu);
        const vec3f_t up = corner_tilt_up_from_quat(imu.quaternion);
        const vec3f_t g  = imu.angular_velocity_rads;
        g_lp.x += WA_STILL_ALPHA * (g.x - g_lp.x);
        g_lp.y += WA_STILL_ALPHA * (g.y - g_lp.y);
        g_lp.z += WA_STILL_ALPHA * (g.z - g_lp.z);

        wa_stance_t st = WA_STANCE_FACE;
        const int  dir   = stance_of(up, &st);
        const bool still = vlen(g_lp) < WA_STILL_RAD_S;
        still_n = (dir >= 0 && still) ? still_n + 1 : 0;

        const int64_t now_us = esp_timer_get_time();
        const bool status_due = (now_us - last_status_us) > 3000000;

        if (still_n >= WA_STILL_N)
        {
            const char *why = NULL;
            if (wa_plan_choose(plan, dir, req, &why))
            {
                *stance = st;
                if (why) { say("note:"); say(why); }
                return dir;
            }
            if (status_due)
            {
                last_status_us = now_us;
                printf("   WAITING - %s\n", why);
            }
            continue;
        }

        if (status_due)
        {
            last_status_us = now_us;
            if (dir < 0)
            {
                say("WAITING - put the cube FLAT on the turntable, one face down.");
            }
            else if (!still)
            {
                printf("   WAITING - it is still moving; let it come to rest.\n");
            }
        }
        if (!spin_hinted && !still &&
            (now_us - begin_us) > (int64_t)WA_SPIN_HINT_S * 1000000)
        {
            spin_hinted = true;
            say("(still turning after a while? stop it gently with a finger, then let go.)");
        }
    }
}

// Countdown, checking the cube stays put; false if it moved.
static bool countdown(int dir)
{
    vec3f_t g_lp = { 0 };
    TickType_t wake = xTaskGetTickCount();

    for (int s = WA_COUNTDOWN_S; s > 0; s--)
    {
        printf("   %d ...\n", s);
        for (int i = 0; i < 1000 / WA_WAIT_PERIOD_MS; i++)
        {
            vTaskDelayUntil(&wake, pdMS_TO_TICKS(WA_WAIT_PERIOD_MS));
            imu_telemetry_t imu;
            orientation_task_get_latest(&imu);
            const vec3f_t g = imu.angular_velocity_rads;
            g_lp.x += WA_STILL_ALPHA * (g.x - g_lp.x);
            g_lp.y += WA_STILL_ALPHA * (g.y - g_lp.y);
            g_lp.z += WA_STILL_ALPHA * (g.z - g_lp.z);
            wa_stance_t st;
            if (stance_of(corner_tilt_up_from_quat(imu.quaternion), &st) != dir ||
                vlen(g_lp) > WA_STILL_RAD_S)
            {
                say("it moved - waiting for it to settle again.");
                return false;
            }
        }
    }
    return true;
}

// One kick: record, step the wheel, record, brake.
static void kick(int wheel, int cmd)
{
    motor_t *m = &s_motors[wheel];
    motor_clear_pulses(m);
    TickType_t wake = xTaskGetTickCount();

    for (int i = 0; i < WA_N; i++)
    {
        if (i == WA_PRE_N)
        {
            // Brake -> set direction -> release: the Nidec only latches DIR
            // from a full stop. Armed only for the kick itself.
            motor_set_armed(true);
            motor_stop(m);
            motor_set_direction(m, cmd > 0);
            motor_set_speed(m, WA_DUTY_STOPPED);
            motor_start(m);
            motor_clear_pulses(m);
            motor_set_speed(m, 255 - (WA_EFFORT_PCT * 255) / 100);
        }
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(WA_PERIOD_MS));

        imu_telemetry_t imu;
        orientation_task_get_latest(&imu);
        s_t[i]    = (float)(i - WA_PRE_N) / WA_HZ;
        s_g[i][0] = imu.angular_velocity_rads.x;
        s_g[i][1] = imu.angular_velocity_rads.y;
        s_g[i][2] = imu.angular_velocity_rads.z;
        s_om[i]   = measure_omega(m, WA_PERIOD_MS / 1000.0f);
    }

    motor_stop(m);
    motor_set_armed(false);
}

static void intro(void)
{
    rule();
    printf("   WHEEL AXIS TEST\n");
    rule();
    say("What this does: spins one wheel for half a second and watches which");
    say("way the cube turns. That tells the firmware how the wheels are");
    say("mounted. Nothing falls over and nothing is at risk.");
    printf("\n");
    say("WHAT YOU NEED: something the cube can sit on that turns freely -");
    say("a lazy Susan, a cake stand, or a microwave glass plate sitting on");
    say("its roller ring. Put that on the table in front of you.");
    printf("\n");
    say("STEP 1: put the cube FLAT on it, any face down.");
    say("STEP 2: take your hands away completely.");
    say("STEP 3: read each instruction as it appears. There is no rush -");
    say("        it waits for the cube to be still before doing anything.");
    printf("\n");
    say("Expect around 8 short kicks in total. After each one the cube turns");
    say("a little and stops. When asked, turn the cube so a DIFFERENT face");
    say("is down, and put it back on the turntable.");
    rule();
    printf("\n");
}

static void wheel_axis_task_fn(void *arg)
{
    while (!orientation_task_is_acquired())
    {
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    vTaskDelay(pdMS_TO_TICKS(2000));

    intro();

    wa_plan_t plan;
    wa_plan_init(&plan);
    bool enc_bad[3] = { false, false, false };
    float enc_seen[3] = { 0, 0, 0 };
    int kick_no = 0;

    while (!wa_plan_done(&plan))
    {
        wa_request_t req;
        wa_stance_t stance;
        const int dir = wait_for_stance(&plan, &req, &stance);

        rule();
        printf("   %d of 3 wheels done. Next: wheel %c.\n",
               wa_plan_confirmed_count(&plan), WHEEL[req.wheel]);
        say("Hands off. It will spin for half a second.");
        if (stance == WA_STANCE_FACE)
        {
            say("The cube may turn a little on the turntable - that is fine.");
        }
        rule();
        if (!countdown(dir))
        {
            continue;
        }

        kick(req.wheel, req.cmd);
        kick_no++;

        const float from = (stance == WA_STANCE_FACE) ? WA_RESP_FACE_FROM_S
                                                     : WA_RESP_EDGE_FROM_S;
        const float to   = (stance == WA_STANCE_FACE) ? WA_RESP_FACE_TO_S
                                                     : WA_RESP_EDGE_TO_S;
        float dw[3], along = 0;
        wa_analyse(s_t, (const float (*)[3])s_g, WA_N, from, to, dw);
        int e_sign = 0;
        const bool tipped = wa_kick_tipped(dw, dir, req.cmd, &e_sign, &along);

        // Encoder: the commanded direction must read with the same sign.
        float om = 0; int k = 0;
        for (int i = 0; i < WA_N; i++)
        {
            if (s_t[i] >= from && s_t[i] <= to) { om += s_om[i]; k++; }
        }
        om = (k > 0) ? om / k : 0;
        enc_seen[req.wheel] = om;
        if (!((req.cmd > 0 && om > 5.0f) || (req.cmd < 0 && om < -5.0f)))
        {
            enc_bad[req.wheel] = true;
        }

        // Dump after the kick, never during it: printf blocks on the UART.
        for (int i = 0; i < WA_N; i++)
        {
            printf("ECSV,%d,%d,%+d,%d,%d,%.3f,%.4f,%.4f,%.4f,%.1f\n",
                   kick_no, req.wheel, req.cmd, dir, (int)stance, (double)s_t[i],
                   (double)s_g[i][0], (double)s_g[i][1], (double)s_g[i][2],
                   (double)s_om[i]);
        }
        printf("EKICK,%d,%d,%+d,%d,%d,%d,%.4f,%.4f,%.4f,%.1f\n", kick_no, req.wheel,
               req.cmd, dir, (int)stance, tipped ? 1 : 0, (double)dw[0],
               (double)dw[1], (double)dw[2], (double)om);

        const char *msg = wa_plan_record(&plan, &req, dir, tipped, e_sign);
        ESP_LOGI(TAG, "kick %d: wheel %c %s, free axis IMU-%c (%s): response "
                      "%+.3f rad/s, wheel %+.0f rad/s -> %s",
                 kick_no, WHEEL[req.wheel], req.cmd > 0 ? "+" : "-", AXIS[dir],
                 stance == WA_STANCE_FACE ? "flat" : "edge", (double)along,
                 (double)om, tipped ? "MOVED" : "no movement");
        rule();
        printf("   %s\n", msg);
        rule();

        vTaskDelay(pdMS_TO_TICKS(WA_AFTER_KICK_MS));
    }

    rule();
    printf("   RESULT - how the wheels are mounted\n");
    rule();
    bool ok = true;
    for (int w = 0; w < 3; w++)
    {
        printf("   wheel %c: %cIMU %c   encoder %s (last read %+.0f rad/s)\n", WHEEL[w],
               plan.sign[w] > 0 ? '+' : '-', AXIS[plan.axis[w]],
               enc_bad[w] ? "WRONG SIGN / NOT TURNING" : "ok", (double)enc_seen[w]);
        if (enc_bad[w]) ok = false;
    }
    if (plan.axis[0] != 1)
    {
        printf("\n   NOTE: wheel X came out along IMU %c, but the edge build balanced\n"
               "   about IMU y using wheel X, so X should be along y. Worth a re-run.\n",
               AXIS[plan.axis[0]]);
    }
    if (!ok)
    {
        printf("\n   PROBLEM: an encoder does not read positive for a positive command.\n"
               "   The corner controller needs that - check that wheel's encoder wiring.\n");
    }
    else
    {
        printf("\n   DONE. Copy these three lines into main/imu/corner_tilt.h:\n\n");
        for (int w = 0; w < 3; w++)
        {
            float v[3] = { 0, 0, 0 };
            v[plan.axis[w]] = (float)plan.sign[w];
            printf("#define CORNER_WHEEL_AXIS_%c_IMU   { %+.1ff, %+.1ff, %+.1ff }\n",
                   WHEEL[w], (double)v[0], (double)v[1], (double)v[2]);
        }
        printf("\n   The stored corner reference does NOT need recapturing for this:\n"
               "   the per-corner wheel signs are recomputed from it at every boot.\n");
    }
    rule();
    say("You can stop the log now (Ctrl+T, then Ctrl+L).");
    ESP_LOGI(TAG, "Wheel axis test complete - all motors stopped and disarmed.");
    vTaskDelete(NULL);
}

esp_err_t wheel_axis_test_task_start(void)
{
    for (int w = 0; w < 3; w++)
    {
        motor_init(&s_motors[w], &s_pins[w]);
        // START low explicitly - see swing_step_task_start().
        motor_stop(&s_motors[w]);
    }

    BaseType_t ok = xTaskCreate(wheel_axis_task_fn, "wheel_axis", 4096, NULL, 5, NULL);
    if (ok != pdPASS)
    {
        ESP_LOGE(TAG, "Failed to create wheel axis task.");
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}
