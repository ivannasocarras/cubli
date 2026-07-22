/*
WebSocket telemetry server: publishes the fused IMU state and reaction
wheel status over WiFi as the same binary packet the BLE characteristic notifies (see
telemetry_packet.h). A low-rate task ticks at ~30 Hz and hands the
actual sending to the esp_http_server task via httpd_queue_work(), so
all socket writes happen on the server's own task - the documented
thread-safe way to push unsolicited WS frames.
*/

#include "ws_telemetry_server.h"

#include <stdbool.h>
#include <stdlib.h>

#include "battery_monitor.h"
#include "cube_mode.h"
#include "imu/orientation_task.h"
#include "telemetry_packet.h"

#include "esp_http_server.h"
#include "esp_log.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "WS_TELEMETRY";

#define WS_TELEMETRY_TASK_STACK_SIZE   3072
#define WS_TELEMETRY_TASK_PRIORITY     4
#define WS_TELEMETRY_PERIOD_MS         33      // ~30 Hz, same as BLE notify rate

static httpd_handle_t s_server = NULL;

// Set while a broadcast is queued but not yet executed, so a slow
// server task drops ticks instead of piling up queued work.
static volatile bool s_broadcast_pending = false;

// The /ws handler is invoked for the HTTP->WS upgrade handshake and for
// every inbound frame. Text frames are offered to cube_mode_apply_command
// (e.g. "MODE=IDLE"); anything unrecognised is drained and discarded, so a
// malformed or unexpected frame can never move the cube.
static esp_err_t ws_handler(httpd_req_t *req)
{
    if (req->method == HTTP_GET)
    {
        ESP_LOGI(TAG, "WebSocket client connected.");
        return ESP_OK;
    }

    httpd_ws_frame_t frame = { 0 };
    esp_err_t ret = httpd_ws_recv_frame(req, &frame, 0); // len only
    if (ret != ESP_OK)
    {
        return ret;
    }

    if (frame.len > 0)
    {
        uint8_t *buf = malloc(frame.len);
        if (buf == NULL)
        {
            return ESP_ERR_NO_MEM;
        }
        frame.payload = buf;
        ret = httpd_ws_recv_frame(req, &frame, frame.len);

        if (ret == ESP_OK && frame.type == HTTPD_WS_TYPE_TEXT)
        {
            cube_mode_apply_command((const char *)buf, (int)frame.len);
        }

        free(buf);
    }

    return ret;
}

static const httpd_uri_t s_ws_uri = {
    .uri          = "/ws",
    .method       = HTTP_GET,
    .handler      = ws_handler,
    .is_websocket = true,
};

// Runs on the esp_http_server task: snapshots the latest telemetry and
// sends it to every client that has completed the WS handshake.
static void broadcast_work(void *arg)
{
    (void)arg;
    s_broadcast_pending = false;

    size_t fd_count = CONFIG_LWIP_MAX_SOCKETS;
    int    fds[CONFIG_LWIP_MAX_SOCKETS];
    if (httpd_get_client_list(s_server, &fd_count, fds) != ESP_OK)
    {
        return;
    }

    imu_telemetry_t telemetry;
    orientation_task_get_latest(&telemetry);
    reaction_wheel_telemetry_t wheels;
    reaction_wheel_task_get_telemetry(&wheels);
    telemetry_packet_t packet = telemetry_packet_pack(&telemetry, &wheels,
                                                      battery_monitor_get_voltage());

    httpd_ws_frame_t frame = {
        .type    = HTTPD_WS_TYPE_BINARY,
        .payload = (uint8_t *)&packet,
        .len     = sizeof(packet),
    };

    for (size_t i = 0; i < fd_count; i++)
    {
        if (httpd_ws_get_fd_info(s_server, fds[i]) != HTTPD_WS_CLIENT_WEBSOCKET)
        {
            continue;
        }

        esp_err_t ret = httpd_ws_send_frame_async(s_server, fds[i], &frame);
        if (ret != ESP_OK)
        {
            ESP_LOGW(TAG, "Send to fd=%d failed (%s).", fds[i], esp_err_to_name(ret));
        }
    }
}

static void ws_telemetry_task(void *arg)
{
    (void)arg;

    while (1)
    {
        if (!s_broadcast_pending)
        {
            s_broadcast_pending = true;
            if (httpd_queue_work(s_server, broadcast_work, NULL) != ESP_OK)
            {
                s_broadcast_pending = false;
            }
        }

        vTaskDelay(pdMS_TO_TICKS(WS_TELEMETRY_PERIOD_MS));
    }
}

esp_err_t ws_telemetry_server_start(void)
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG(); // port 80

    esp_err_t ret = httpd_start(&s_server, &config);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to start HTTP server: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = httpd_register_uri_handler(s_server, &s_ws_uri);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to register /ws handler: %s", esp_err_to_name(ret));
        httpd_stop(s_server);
        s_server = NULL;
        return ret;
    }

    BaseType_t ok = xTaskCreate(ws_telemetry_task, "ws_telemetry",
                                 WS_TELEMETRY_TASK_STACK_SIZE, NULL,
                                 WS_TELEMETRY_TASK_PRIORITY, NULL);
    if (ok != pdPASS)
    {
        ESP_LOGE(TAG, "Failed to create telemetry broadcast task.");
        httpd_stop(s_server);
        s_server = NULL;
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "WebSocket telemetry available at /ws (port %d).", config.server_port);
    return ESP_OK;
}
