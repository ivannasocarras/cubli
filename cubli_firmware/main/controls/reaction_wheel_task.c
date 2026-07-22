/*
Reaction wheel control: drives the three axis-mounted motors toward
correcting whatever tilt orientation_task currently sees. This is a
deliberately simple bang-bang response (spin one way past a deadband,
the other way past it on the other side, otherwise hold still) - not
a proportional/PID/LQR controller. Tuned balancing control is a
separate, later step (see the app's LQR tab).
*/
 
#include "reaction_wheel_task.h"

#include <math.h>

#include "motor.h"
#include "pin.h"
#include "imu/orientation_task.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

static const char *TAG = "REACTION_WHEEL";

#define REACTION_WHEEL_TASK_STACK_SIZE  3072
#define REACTION_WHEEL_TASK_PRIORITY    5
#define REACTION_WHEEL_TASK_PERIOD_MS   10      // 100 Hz

// Below this tilt (radians), the wheel holds still instead of
// chattering direction back and forth around zero.
#define REACTION_WHEEL_DEADBAND_RAD     0.02f    // ~1.1 degrees

// Fixed spin speed once a wheel is correcting - not proportional to
// tilt magnitude yet, just "on toward correction, off inside the
// deadband". 0 = full speed, 255 = stopped (inverted PWM logic).
#define REACTION_WHEEL_DUTY_CYCLE       180

// Motor direction test mode: set to 1 (and rebuild + flash) to make
// every wheel ignore the IMU and cycle CW -> stop -> CCW -> stop
// forever, logging commanded direction and measured RPM each phase.
// Isolates the DIR line and wiring from IMU/controller behavior: if a
// wheel doesn't reverse under this test, the fault is electrical, not
// control logic. Always ship with 0.
#define REACTION_WHEEL_TEST_MODE        0
#define REACTION_WHEEL_TEST_PHASE_MS    3000

// Nidec 24H built-in encoder: 100 pulses per revolution per channel.
// The PCNT decode in motor_init() counts both edges of channel A (2x
// quadrature), so one mechanical revolution = 200 counts. If displayed
// RPM is off by a fixed factor, this is the constant to correct.
#define REACTION_WHEEL_ENC_COUNTS_PER_REV   200.0f

// At 100 Hz the per-cycle count delta is only a handful of counts, so
// raw RPM is heavily quantized - smooth it with an EMA before
// publishing. Higher alpha = snappier but noisier readout.
#define REACTION_WHEEL_RPM_FILTER_ALPHA     0.2f

typedef enum
{
    REACTION_WHEEL_AXIS_X,
    REACTION_WHEEL_AXIS_Y,
    REACTION_WHEEL_AXIS_Z,
} reaction_wheel_axis_t;

typedef struct
{
    reaction_wheel_axis_t axis;
    motor_t                motor;
    float                  rpm_filtered;
} reaction_wheel_t;

static const motor_pins_t s_motor_x_pins = {
    .pwm_pin = MOTOR_X_PWM_PIN,
    .dir_pin = MOTOR_X_DIR_PIN,
    .start_pin = MOTOR_X_START_PIN,
    .enc_a_pin = MOTOR_X_ENC_A_PIN,
    .enc_b_pin = MOTOR_X_ENC_B_PIN,
    .pwm_channel = LEDC_CHANNEL_0,
};

static const motor_pins_t s_motor_y_pins = {
    .pwm_pin = MOTOR_Y_PWM_PIN,
    .dir_pin = MOTOR_Y_DIR_PIN,
    .start_pin = MOTOR_Y_START_PIN,
    .enc_a_pin = MOTOR_Y_ENC_A_PIN,
    .enc_b_pin = MOTOR_Y_ENC_B_PIN,
    .pwm_channel = LEDC_CHANNEL_1,
};

static const motor_pins_t s_motor_z_pins = {
    .pwm_pin = MOTOR_Z_PWM_PIN,
    .dir_pin = MOTOR_Z_DIR_PIN,
    .start_pin = MOTOR_Z_START_PIN,
    .enc_a_pin = MOTOR_Z_ENC_A_PIN,
    .enc_b_pin = MOTOR_Z_ENC_B_PIN,
    .pwm_channel = LEDC_CHANNEL_2,
};

static reaction_wheel_t s_wheels[3];

// Published copy of the latest per-wheel status, guarded like
// orientation_task's telemetry so transports can read it any time.
static SemaphoreHandle_t          s_telemetry_mutex;
static reaction_wheel_telemetry_t s_telemetry;

// Wheel speed from the encoder count accumulated since the previous
// cycle. The count is cleared on every read, so PCNT never gets near
// its +/-32767 limits (which would silently wrap the count and produce
// a garbage delta once every couple of seconds at full speed).
static float reaction_wheel_measure_rpm(reaction_wheel_t *wheel, float dt_s)
{
    int32_t delta = motor_get_pulses(&wheel->motor);
    motor_clear_pulses(&wheel->motor);

    if (dt_s <= 0.0f)
    {
        return wheel->rpm_filtered;
    }

    float rpm_raw = ((float)delta / REACTION_WHEEL_ENC_COUNTS_PER_REV) / dt_s * 60.0f;
    wheel->rpm_filtered += REACTION_WHEEL_RPM_FILTER_ALPHA * (rpm_raw - wheel->rpm_filtered);
    return wheel->rpm_filtered;
}

static float euler_angle_for_axis(const euler_angles_t *euler, reaction_wheel_axis_t axis)
{
    switch (axis)
    {
    case REACTION_WHEEL_AXIS_X:
        return euler->roll;
    case REACTION_WHEEL_AXIS_Y:
        return euler->pitch;
    case REACTION_WHEEL_AXIS_Z:
        return euler->yaw;
    }
    return 0.0f;
}

// Positive tilt -> spin clockwise ("right"), negative -> counter-
// clockwise ("left"), inside the deadband -> hold still. Unused (and
// compiled out) while the direction test mode is driving the wheels.
#if !REACTION_WHEEL_TEST_MODE
static void reaction_wheel_apply(reaction_wheel_t *wheel, float angle_rad)
{
    if (fabsf(angle_rad) < REACTION_WHEEL_DEADBAND_RAD)
    {
        motor_set_speed(&wheel->motor, 255); // stopped (inverted duty)
        return;
    }

    bool clockwise = angle_rad > 0.0f;
    motor_set_direction(&wheel->motor, clockwise);
    motor_set_speed(&wheel->motor, REACTION_WHEEL_DUTY_CYCLE);
}
#endif // !REACTION_WHEEL_TEST_MODE

#if REACTION_WHEEL_TEST_MODE
// Phases of the direction test cycle. The stop phases matter: the
// Nidec driver takes a hard reversal as a big current spike, and the
// pause also makes it obvious by eye where one direction ends.
typedef enum
{
    TEST_PHASE_CW,
    TEST_PHASE_STOP_AFTER_CW,
    TEST_PHASE_CCW,
    TEST_PHASE_STOP_AFTER_CCW,
} test_phase_t;

static void reaction_wheel_apply_test_phase(test_phase_t phase)
{
    bool spinning = (phase == TEST_PHASE_CW || phase == TEST_PHASE_CCW);

    for (int i = 0; i < 3; i++)
    {
        if (spinning)
        {
            motor_set_direction(&s_wheels[i].motor, phase == TEST_PHASE_CW);
            motor_set_speed(&s_wheels[i].motor, REACTION_WHEEL_DUTY_CYCLE);
        }
        else
        {
            motor_set_speed(&s_wheels[i].motor, 255); // stopped (inverted duty)
        }
    }

    const char *label = phase == TEST_PHASE_CW  ? "CW"
                      : phase == TEST_PHASE_CCW ? "CCW"
                                                : "STOP";
    ESP_LOGI(TAG, "[TEST] commanding %s (RPM x/y/z: %.0f / %.0f / %.0f)",
             label,
             s_wheels[0].rpm_filtered, s_wheels[1].rpm_filtered, s_wheels[2].rpm_filtered);
}
#endif // REACTION_WHEEL_TEST_MODE

static void reaction_wheel_task_fn(void *arg)
{
    int64_t last_us = esp_timer_get_time();

#if REACTION_WHEEL_TEST_MODE
    test_phase_t test_phase = TEST_PHASE_CW;
    int64_t      phase_started_us = last_us;
    reaction_wheel_apply_test_phase(test_phase);
#endif

    while (1)
    {
        imu_telemetry_t telemetry;
        orientation_task_get_latest(&telemetry);

        int64_t now_us = esp_timer_get_time();
        float dt_s = (now_us - last_us) / 1000000.0f;
        last_us = now_us;

        reaction_wheel_telemetry_t status;

#if REACTION_WHEEL_TEST_MODE
        if ((now_us - phase_started_us) / 1000 >= REACTION_WHEEL_TEST_PHASE_MS)
        {
            phase_started_us = now_us;
            test_phase = (test_phase + 1) % 4;
            reaction_wheel_apply_test_phase(test_phase);
        }
#endif

        for (int i = 0; i < 3; i++)
        {
            float angle = euler_angle_for_axis(&telemetry.euler, s_wheels[i].axis);
#if !REACTION_WHEEL_TEST_MODE
            reaction_wheel_apply(&s_wheels[i], angle);
#endif

            status.wheel[i] = (reaction_wheel_status_t){
                .rpm               = reaction_wheel_measure_rpm(&s_wheels[i], dt_s),
                .target_angle_rad  = 0.0f, // bang-bang always drives toward upright
                .current_angle_rad = angle,
            };
        }

        xSemaphoreTake(s_telemetry_mutex, portMAX_DELAY);
        s_telemetry = status;
        xSemaphoreGive(s_telemetry_mutex);

        vTaskDelay(pdMS_TO_TICKS(REACTION_WHEEL_TASK_PERIOD_MS));
    }
}

esp_err_t reaction_wheel_task_start(void)
{
    s_telemetry_mutex = xSemaphoreCreateMutex();
    if (s_telemetry_mutex == NULL)
    {
        ESP_LOGE(TAG, "Failed to create telemetry mutex.");
        return ESP_ERR_NO_MEM;
    }

    s_wheels[0].axis = REACTION_WHEEL_AXIS_X;
    s_wheels[1].axis = REACTION_WHEEL_AXIS_Y;
    s_wheels[2].axis = REACTION_WHEEL_AXIS_Z;

    motor_init(&s_wheels[0].motor, &s_motor_x_pins);
    motor_init(&s_wheels[1].motor, &s_motor_y_pins);
    motor_init(&s_wheels[2].motor, &s_motor_z_pins);

    // Motors boot disarmed; this mode drives them for its whole lifetime, so
    // it takes the interlock up front. motor_start() is a no-op before this.
    motor_set_armed(true);

    motor_start(&s_wheels[0].motor);
    motor_start(&s_wheels[1].motor);
    motor_start(&s_wheels[2].motor);

    BaseType_t ok = xTaskCreate(reaction_wheel_task_fn, "reaction_wheel_task",
                                 REACTION_WHEEL_TASK_STACK_SIZE, NULL,
                                 REACTION_WHEEL_TASK_PRIORITY, NULL);
    if (ok != pdPASS)
    {
        ESP_LOGE(TAG, "Failed to create reaction wheel task.");
        return ESP_ERR_NO_MEM;
    }

    return ESP_OK;
}

void reaction_wheel_task_get_telemetry(reaction_wheel_telemetry_t *out)
{
    if (s_telemetry_mutex == NULL)
    {
        *out = (reaction_wheel_telemetry_t){ 0 };
        return;
    }

    xSemaphoreTake(s_telemetry_mutex, portMAX_DELAY);
    *out = s_telemetry;
    xSemaphoreGive(s_telemetry_mutex);
}
