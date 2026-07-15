#ifndef MOTOR_H
#define MOTOR_H

#include <stdbool.h>
#include <stdint.h>

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/pulse_cnt.h"

// PWM Settings shared by every motor instance.
#define MOTOR_PWM_FREQ      20000           // 20kHz
#define MOTOR_PWM_MODE      LEDC_LOW_SPEED_MODE

// Pin + LEDC channel assignment for one motor. Each motor needs its
// own PWM channel and encoder pins so multiple motors can run at
// once - see reaction_wheel_task.c for the X/Y/Z instances.
typedef struct
{
    gpio_num_t     pwm_pin;
    gpio_num_t     dir_pin;
    gpio_num_t     start_pin;
    gpio_num_t     enc_a_pin;
    gpio_num_t     enc_b_pin;
    ledc_channel_t pwm_channel;
} motor_pins_t;

// A single motor's hardware handle. Zero-initialize and pass to
// motor_init() before using any other motor_* function on it.
typedef struct
{
    motor_pins_t          pins;
    pcnt_unit_handle_t    pcnt_unit;
    pcnt_channel_handle_t pcnt_chan_a;
} motor_t;

void    motor_init(motor_t *motor, const motor_pins_t *pins);
void    motor_set_speed(motor_t *motor, int duty_cycle); // 0 (Full Speed) to 255 (Stop) due to inversion
void    motor_set_direction(motor_t *motor, bool clockwise);
void    motor_start(motor_t *motor);
void    motor_stop(motor_t *motor);
int32_t motor_get_pulses(motor_t *motor);
void    motor_clear_pulses(motor_t *motor);

#endif // MOTOR_H
