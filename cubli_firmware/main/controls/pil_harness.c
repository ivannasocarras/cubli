/*
Processor-in-the-loop harness: MATLAB simulates the cube, this runs the real
control law on it. See pil_harness.h for the protocol.

The point is that balance_control_step() here is the identical function the
200 Hz balance task calls - not a copy - so a passing PIL run is evidence
about the shipped code rather than about a test double.
*/

#include "pil_harness.h"

#include <stdio.h>
#include <string.h>

#include "balance_control.h"

#include "driver/uart.h"
#include "driver/uart_vfs.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "PIL";

#define PIL_TASK_STACK_SIZE     4096
#define PIL_TASK_PRIORITY       5
#define PIL_LINE_MAX            128
#define PIL_UART_RX_BUF         512

// stdin is non-blocking by default on ESP-IDF, so fgets() would spin instead
// of waiting for the host. Installing the UART driver and pointing the VFS at
// it makes reads block properly.
static esp_err_t pil_console_blocking(void)
{
    esp_err_t ret = uart_driver_install(UART_NUM_0, PIL_UART_RX_BUF, 0, 0, NULL, 0);
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE)   // already installed is fine
    {
        return ret;
    }

    uart_vfs_dev_use_driver(UART_NUM_0);
    setvbuf(stdin, NULL, _IONBF, 0);
    return ESP_OK;
}

static void pil_harness_task_fn(void *arg)
{
    char line[PIL_LINE_MAX];
    bool dir_cw = true;     // latched direction, exactly as the real task keeps it

    if (pil_console_blocking() != ESP_OK)
    {
        ESP_LOGE(TAG, "Could not put the console into blocking mode.");
        vTaskDelete(NULL);
        return;
    }

    // Announce readiness so the host can sync before the first exchange.
    printf("PILREADY\n");
    fflush(stdout);

    while (1)
    {
        if (fgets(line, sizeof(line), stdin) == NULL)
        {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        // Ignore anything that isn't a query - keeps stray console noise or a
        // half-line from a host reset from being parsed as state.
        if (strncmp(line, "PILQ,", 5) != 0)
        {
            if (strncmp(line, "PILPING", 7) == 0)
            {
                printf("PILREADY\n");
                fflush(stdout);
            }
            continue;
        }

        float theta = 0.0f, theta_dot = 0.0f, omega = 0.0f;
        if (sscanf(line + 5, "%f,%f,%f", &theta, &theta_dot, &omega) != 3)
        {
            printf("PILERR,parse\n");
            fflush(stdout);
            continue;
        }

        // The real control law, unmodified.
        balance_command_t cmd = balance_control_step(theta, theta_dot, omega, dir_cw);
        dir_cw = cmd.dir_cw;

        printf("PILR,%.4f,%.3f,%d,%d\n",
               (double)cmd.omega_cmd, (double)cmd.effort_pct,
               cmd.dir_cw ? 1 : 0, cmd.stopped ? 1 : 0);
        fflush(stdout);
    }
}

esp_err_t pil_harness_task_start(void)
{
    BaseType_t ok = xTaskCreate(pil_harness_task_fn, "pil_harness",
                                PIL_TASK_STACK_SIZE, NULL,
                                PIL_TASK_PRIORITY, NULL);
    if (ok != pdPASS)
    {
        ESP_LOGE(TAG, "Failed to create PIL harness task.");
        return ESP_ERR_NO_MEM;
    }

    return ESP_OK;
}
