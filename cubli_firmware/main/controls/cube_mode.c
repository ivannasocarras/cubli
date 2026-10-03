/*
The operator's commanded mode, set from the app and read by the control task.

Entering IDLE disarms the motor driver outright rather than just asking the
controller to stop: the interlock lives in motor.c, so once IDLE is commanded
no control path can turn a wheel even if it keeps issuing speed commands.
*/

#include "cube_mode.h"

#include <string.h>

#include "motor.h"

#include "esp_log.h"

static const char *TAG = "CUBE_MODE";

// Plain integer, written and read atomically on the ESP32 - no mutex needed
// for a single word, and the control task only ever reads it.
static volatile cube_mode_t s_mode = CUBE_MODE_IDLE;

const char *cube_mode_name(cube_mode_t mode)
{
    switch (mode)
    {
    case CUBE_MODE_IDLE:    return "IDLE";
    case CUBE_MODE_BALANCE: return "BALANCE";
    case CUBE_MODE_CORNER:  return "CORNER";
    }
    return "?";
}

void cube_mode_set(cube_mode_t mode)
{
    if (mode == s_mode)
    {
        return;
    }

    s_mode = mode;
    ESP_LOGW(TAG, "Mode -> %s", cube_mode_name(mode));

    // Disarm the moment IDLE is requested, without waiting for the control
    // task's next cycle. Arming is NOT done here: that is the controller's
    // decision, made only once it is genuinely ready to drive (see
    // balance_task.c), so commanding BALANCE never spins a wheel by itself.
    if (mode == CUBE_MODE_IDLE)
    {
        motor_set_armed(false);
    }
}

cube_mode_t cube_mode_get(void)
{
    return s_mode;
}

bool cube_mode_apply_command(const char *text, int len)
{
    // Bound the copy: frames arrive off the network and are not terminated.
    char buf[32];
    if (text == NULL || len <= 0 || len >= (int)sizeof(buf))
    {
        return false;
    }
    memcpy(buf, text, len);
    buf[len] = '\0';

    if (strncmp(buf, "MODE=", 5) != 0)
    {
        return false;
    }

    const char *arg = buf + 5;

    if (strcmp(arg, "IDLE") == 0)
    {
        cube_mode_set(CUBE_MODE_IDLE);
        return true;
    }
    if (strcmp(arg, "BALANCE") == 0)
    {
        cube_mode_set(CUBE_MODE_BALANCE);
        return true;
    }
    if (strcmp(arg, "CORNER") == 0)
    {
        cube_mode_set(CUBE_MODE_CORNER);
        return true;
    }

    ESP_LOGW(TAG, "Unknown mode '%s' ignored.", arg);
    return false;
}
