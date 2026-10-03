/*
Processor-in-the-loop harness: MATLAB simulates the cube, this runs the real
control law on it. See pil_harness.h for the protocol.

The point is that the control laws reached from here are the identical
functions the 200 Hz tasks call - not copies - so a passing PIL run is evidence
about the shipped code rather than about a test double.

The request/reply logic lives in pil_protocol.c, which has no UART or RTOS
dependency and is host-tested by tools/test_pil_protocol.c. This file is only
the serial loop: make stdin block, read a line, hand it over, print the reply.
*/

#include "pil_harness.h"

#include <stdio.h>
#include <string.h>

#include "pil_protocol.h"

#include "driver/uart.h"
#include "driver/uart_vfs.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "PIL";

#define PIL_TASK_STACK_SIZE     4096
#define PIL_TASK_PRIORITY       5
#define PIL_LINE_MAX            128
// A PILKC gain echo is 21 numbers plus the tag - the longest reply by far.
#define PIL_REPLY_MAX           320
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
    char reply[PIL_REPLY_MAX];
    pil_state_t state;
    pil_state_init(&state);

    if (pil_console_blocking() != ESP_OK)
    {
        ESP_LOGE(TAG, "Could not put the console into blocking mode.");
        vTaskDelete(NULL);
        return;
    }

    // Silence the log system: this is a synchronous text protocol on the same
    // console, so any task that logs mid-exchange interleaves noise into the
    // host's reads. Errors are still reported, as explicit PILERR lines.
    esp_log_level_set("*", ESP_LOG_NONE);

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

        if (pil_handle_line(line, &state, reply, sizeof(reply)))
        {
            printf("%s\n", reply);
            fflush(stdout);
        }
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
