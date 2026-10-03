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

// ------- Global arm / disarm -------
// A hard interlock, enforced here in the driver rather than in each control
// task: while disarmed, motor_set_speed() is forced to stopped and
// motor_start() refuses to release the brake, so NO control path can spin a
// wheel - not a bug in the balance task, not a stale command, not a mode
// that forgot to check. Disarming also immediately brakes every motor that
// has been through motor_init().
//
// Motors boot DISARMED. Whichever mode owns them has to arm them explicitly.
void    motor_set_armed(bool armed);
bool    motor_is_armed(void);

// ------- Quiesce every motor pin, before anything else -------
// CALL THIS FIRST IN app_main, ahead of any other bring-up.
//
// motor_init() leaves the pins safe, but it does not run until the mode's task
// starts - which is after the IMU comes up and after the gyro calibration, and
// that calibration takes SECONDS of holding the cube still. Until then every
// PWM, DIR and START pin sits in its reset state: undriven.
//
// That is not benign. The PWM logic is INVERTED, so an undriven (low) line
// reads as FULL SPEED, and an undriven START can read as "brake released". The
// result is all three wheels free to spin at full throttle for the whole of
// boot - observed on the bench 2026-10-03.
//
// It also corrupts what follows: the gyro bias is measured during exactly that
// window, so spinning wheels teach the filter the wrong "zero rotation", and
// every tilt estimate afterwards inherits it.
//
// This drives all nine pins to their safe levels with plain GPIO - PWM high
// (inverted: high = stopped), START low (hard brake) - so the wheels are dead
// from the first instruction. motor_init() later reconfigures PWM as LEDC with
// duty 255, which is the same level, so there is no glitch at the handover.
void    motor_pins_quiesce(void);

void    motor_init(motor_t *motor, const motor_pins_t *pins);
void    motor_set_speed(motor_t *motor, int duty_cycle); // 0 (Full Speed) to 255 (Stop) due to inversion
void    motor_set_direction(motor_t *motor, bool clockwise);
void    motor_start(motor_t *motor);
void    motor_stop(motor_t *motor);
int32_t motor_get_pulses(motor_t *motor);
void    motor_clear_pulses(motor_t *motor);

#endif // MOTOR_H
