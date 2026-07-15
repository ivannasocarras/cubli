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
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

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
// clockwise ("left"), inside the deadband -> hold still.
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

static void reaction_wheel_task_fn(void *arg)
{
    while (1)
    {
        imu_telemetry_t telemetry;
        orientation_task_get_latest(&telemetry);

        for (int i = 0; i < 3; i++)
        {
            float angle = euler_angle_for_axis(&telemetry.euler, s_wheels[i].axis);
            reaction_wheel_apply(&s_wheels[i], angle);
        }

        vTaskDelay(pdMS_TO_TICKS(REACTION_WHEEL_TASK_PERIOD_MS));
    }
}

esp_err_t reaction_wheel_task_start(void)
{
    s_wheels[0].axis = REACTION_WHEEL_AXIS_X;
    s_wheels[1].axis = REACTION_WHEEL_AXIS_Y;
    s_wheels[2].axis = REACTION_WHEEL_AXIS_Z;

    motor_init(&s_wheels[0].motor, &s_motor_x_pins);
    motor_init(&s_wheels[1].motor, &s_motor_y_pins);
    motor_init(&s_wheels[2].motor, &s_motor_z_pins);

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
