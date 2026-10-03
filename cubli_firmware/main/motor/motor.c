#include "motor.h"
#include "pin.h"
#include "esp_log.h"

static const char *TAG = "MOTOR";

// Every motor that has been through motor_init(), so disarming can brake all
// of them without the caller having to hand them back.
#define MOTOR_MAX_INSTANCES 4
static motor_t *s_instances[MOTOR_MAX_INSTANCES];
static int      s_instance_count;

// Boots disarmed: nothing spins until a mode explicitly asks for it.
static bool s_armed = false;

bool motor_is_armed(void)
{
    return s_armed;
}

void motor_set_armed(bool armed)
{
    if (armed == s_armed)
    {
        return;
    }

    s_armed = armed;

    if (!armed)
    {
        // Brake everything on the way down. Order matters: clear s_armed
        // first (above) so motor_stop's set_speed cannot be re-raised by a
        // control task racing us on another core.
        for (int i = 0; i < s_instance_count; i++)
        {
            motor_stop(s_instances[i]);
        }
    }

    ESP_LOGW(TAG, "Motors %s.", armed ? "ARMED" : "DISARMED (interlock engaged)");
}

void motor_pins_quiesce(void)
{
    // Every motor's control pins, from pin.h - not from the per-mode pin
    // tables, because this has to cover axes the running mode never inits.
    const gpio_num_t pwm[]   = { MOTOR_X_PWM_PIN,   MOTOR_Y_PWM_PIN,   MOTOR_Z_PWM_PIN };
    const gpio_num_t dir[]   = { MOTOR_X_DIR_PIN,   MOTOR_Y_DIR_PIN,   MOTOR_Z_DIR_PIN };
    const gpio_num_t start[] = { MOTOR_X_START_PIN, MOTOR_Y_START_PIN, MOTOR_Z_START_PIN };

    uint64_t mask = 0;
    for (int i = 0; i < 3; i++)
    {
        mask |= (1ULL << pwm[i]) | (1ULL << dir[i]) | (1ULL << start[i]);
    }

    gpio_config_t io = {
        .pin_bit_mask = mask,
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);

    for (int i = 0; i < 3; i++)
    {
        gpio_set_level(pwm[i], 1);    // inverted PWM: high = stopped
        gpio_set_level(start[i], 0);  // START low = hard brake
        gpio_set_level(dir[i], 0);    // irrelevant while braked, but defined
    }

    ESP_LOGW(TAG, "Motor pins quiesced (PWM stopped, brakes on) before bring-up.");
}

// LEDC timer is shared by every motor instance (same frequency/
// resolution for all of them) - only the channel differs per motor.
// Reconfiguring it on every motor_init() call is redundant but
// harmless, and keeps each motor_init() call self-contained instead
// of requiring callers to init the timer separately first.
static void motor_configure_shared_timer(void)
{
    ledc_timer_config_t ledc_timer = {
        .speed_mode       = MOTOR_PWM_MODE,
        .duty_resolution  = LEDC_TIMER_8_BIT, // Range 0-255
        .timer_num        = LEDC_TIMER_0,
        .freq_hz          = MOTOR_PWM_FREQ,
        .clk_cfg          = LEDC_AUTO_CLK
    };
    ledc_timer_config(&ledc_timer);
}

void motor_init(motor_t *motor, const motor_pins_t *pins) {
    motor->pins = *pins;

    // 1. Configure standard Control GPIOs
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << motor->pins.dir_pin) | (1ULL << motor->pins.start_pin),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io_conf);

    // 2. Configure LEDC for 20kHz Inverted PWM
    motor_configure_shared_timer();

    ledc_channel_config_t ledc_channel = {
        .speed_mode     = MOTOR_PWM_MODE,
        .channel        = motor->pins.pwm_channel,
        .timer_sel      = LEDC_TIMER_0,
        .intr_type      = LEDC_INTR_DISABLE,
        .gpio_num       = motor->pins.pwm_pin,
        .duty           = 255, // Inverted logic: Start completely stopped
        .hpoint         = 0
    };
    ledc_channel_config(&ledc_channel);

    // 3. Configure Hardware Pulse Counter (PCNT) for Quadrature Encoder
    // Return values are checked here because a silent PCNT init failure looks
    // exactly like a dead encoder: every read comes back 0.
    pcnt_unit_config_t unit_config = {
        .high_limit = 32767,
        .low_limit = -32768,
    };
    ESP_ERROR_CHECK(pcnt_new_unit(&unit_config, &motor->pcnt_unit));

    // Reject glitches shorter than a few hundred ns of the APB clock. Cheap
    // insurance against ringing on the encoder line producing miscounts; also a
    // no-op if the line is clean.
    pcnt_glitch_filter_config_t filter = { .max_glitch_ns = 1000 };
    ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(motor->pcnt_unit, &filter));

    pcnt_chan_config_t chan_a_config = {
        .edge_gpio_num = motor->pins.enc_a_pin,
        .level_gpio_num = motor->pins.enc_b_pin,
    };
    ESP_ERROR_CHECK(pcnt_new_channel(motor->pcnt_unit, &chan_a_config, &motor->pcnt_chan_a));

    // The Nidec encoder/FG outputs are open-collector: without a pull-up the
    // line floats and PCNT never sees a clean edge, so every wheel reads 0 rad/s
    // even while spinning. PCNT routing doesn't set the pull, so do it here.
    // NOTE: the internal pull-up is weak (~45 kohm); at speed the pulse train is
    // tens of kHz and the RC edge may be too slow to count reliably. If counts
    // appear but read low/erratic, add external ~4.7-10 kohm pull-ups on the PCB.
    gpio_set_pull_mode(motor->pins.enc_a_pin, GPIO_PULLUP_ONLY);
    gpio_set_pull_mode(motor->pins.enc_b_pin, GPIO_PULLUP_ONLY);

    // Decode Quadrature behavior (Accounts for Transistor Inversion implicitly)
    pcnt_channel_set_edge_action(motor->pcnt_chan_a, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE);
    pcnt_channel_set_level_action(motor->pcnt_chan_a, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);

    pcnt_unit_enable(motor->pcnt_unit);
    pcnt_unit_start(motor->pcnt_unit);

    // Register for the global disarm sweep.
    if (s_instance_count < MOTOR_MAX_INSTANCES)
    {
        s_instances[s_instance_count++] = motor;
    }
    else
    {
        ESP_LOGE(TAG, "More than %d motors initialised - disarm cannot reach this one.",
                 MOTOR_MAX_INSTANCES);
    }

    // Default safe initial state
    motor_stop(motor);
}

void motor_set_speed(motor_t *motor, int duty_cycle) {
    // The interlock. Any speed request while disarmed becomes "stopped"
    // (inverted duty: 255), so a control task that keeps commanding through
    // an idle state still cannot turn a wheel.
    if (!s_armed) duty_cycle = 255;
    if (duty_cycle < 0) duty_cycle = 0;
    if (duty_cycle > 255) duty_cycle = 255;
    ledc_set_duty(MOTOR_PWM_MODE, motor->pins.pwm_channel, duty_cycle);
    ledc_update_duty(MOTOR_PWM_MODE, motor->pins.pwm_channel);
}

void motor_set_direction(motor_t *motor, bool clockwise) {
    gpio_set_level(motor->pins.dir_pin, clockwise ? 1 : 0);
}

void motor_start(motor_t *motor) {
    if (!s_armed) {
        // Refuse to release the brake while disarmed.
        return;
    }
    gpio_set_level(motor->pins.start_pin, 1); // Yellow HIGH = Release safety lock
}

void motor_stop(motor_t *motor) {
    motor_set_speed(motor, 255);              // 255 = 0% forward potential (inverted logic)
    gpio_set_level(motor->pins.start_pin, 0); // Yellow LOW = Hard Emergency Brake
}

int32_t motor_get_pulses(motor_t *motor) {
    int pulse_count = 0;
    pcnt_unit_get_count(motor->pcnt_unit, &pulse_count);
    return pulse_count;
}

void motor_clear_pulses(motor_t *motor) {
    pcnt_unit_clear_count(motor->pcnt_unit);
}
