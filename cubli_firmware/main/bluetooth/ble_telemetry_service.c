/*
BLE telemetry service: publishes the fused IMU state (quaternion, Euler
angles, angular velocity) computed by orientation_task as a single
READ + NOTIFY GATT characteristic. A dedicated low-rate task pulls the
latest value from orientation_task_get_latest() and notifies it to
whichever central has subscribed - decoupled from the 200Hz filter loop
so the BLE notify rate is independent and easy to tune.
*/

#include "ble_telemetry_service.h"

#include "battery_monitor.h"
#include "imu/orientation_task.h"
#include "telemetry_packet.h"

#include "esp_log.h"
#include "host/ble_hs.h"
#include "host/ble_gatt.h"
#include "host/ble_uuid.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "BLE_TELEMETRY";

#define BLE_TELEMETRY_NOTIFY_TASK_STACK_SIZE   3072
#define BLE_TELEMETRY_NOTIFY_TASK_PRIORITY     4
#define BLE_TELEMETRY_NOTIFY_PERIOD_MS         33      // ~30 Hz

// 5b1e0001-fee7-4c3b-8b3e-1a2b3c4d5e6f, byte-reversed for BLE_UUID128_INIT
// (NimBLE stores 128-bit UUIDs in little-endian wire order).
static const ble_uuid128_t s_telemetry_svc_uuid =
    BLE_UUID128_INIT(0x6f, 0x5e, 0x4d, 0x3c, 0x2b, 0x1a, 0x3e, 0x8b,
                      0x3b, 0x4c, 0xe7, 0xfe, 0x01, 0x00, 0x1e, 0x5b);

// 5b1e0002-fee7-4c3b-8b3e-1a2b3c4d5e6f
static const ble_uuid128_t s_telemetry_chr_uuid =
    BLE_UUID128_INIT(0x6f, 0x5e, 0x4d, 0x3c, 0x2b, 0x1a, 0x3e, 0x8b,
                      0x3b, 0x4c, 0xe7, 0xfe, 0x02, 0x00, 0x1e, 0x5b);

static uint16_t s_telemetry_val_handle;
static uint16_t s_conn_handle    = BLE_HS_CONN_HANDLE_NONE;
static bool     s_notify_enabled = false;

static int telemetry_chr_access_cb(uint16_t conn_handle, uint16_t attr_handle,
                                    struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn_handle;
    (void)attr_handle;
    (void)arg;

    if (ctxt->op != BLE_GATT_ACCESS_OP_READ_CHR)
    {
        return BLE_ATT_ERR_UNLIKELY;
    }

    imu_telemetry_t telemetry;
    orientation_task_get_latest(&telemetry);
    reaction_wheel_telemetry_t wheels;
    reaction_wheel_task_get_telemetry(&wheels);
    telemetry_packet_t packet = telemetry_packet_pack(&telemetry, &wheels,
                                                      battery_monitor_get_voltage());

    int rc = os_mbuf_append(ctxt->om, &packet, sizeof(packet));
    return rc == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}

static const struct ble_gatt_svc_def s_gatt_svcs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &s_telemetry_svc_uuid.u,
        .characteristics = (struct ble_gatt_chr_def[]){
            {
                .uuid = &s_telemetry_chr_uuid.u,
                .access_cb = telemetry_chr_access_cb,
                .val_handle = &s_telemetry_val_handle,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
            },
            { 0 },
        },
    },
    { 0 },
};

static void ble_telemetry_notify_task(void *arg)
{
    (void)arg;

    while (1)
    {
        if (s_notify_enabled && s_conn_handle != BLE_HS_CONN_HANDLE_NONE)
        {
            imu_telemetry_t telemetry;
            orientation_task_get_latest(&telemetry);
            reaction_wheel_telemetry_t wheels;
            reaction_wheel_task_get_telemetry(&wheels);
            telemetry_packet_t packet = telemetry_packet_pack(&telemetry, &wheels,
                                                              battery_monitor_get_voltage());

            struct os_mbuf *om = ble_hs_mbuf_from_flat(&packet, sizeof(packet));
            if (om != NULL)
            {
                int rc = ble_gatts_notify_custom(s_conn_handle, s_telemetry_val_handle, om);
                if (rc != 0)
                {
                    ESP_LOGW(TAG, "Notify failed: rc=%d", rc);
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(BLE_TELEMETRY_NOTIFY_PERIOD_MS));
    }
}

esp_err_t ble_telemetry_service_init(void)
{
    int rc = ble_gatts_count_cfg(s_gatt_svcs);
    if (rc != 0)
    {
        ESP_LOGE(TAG, "Failed to count GATT service config: rc=%d", rc);
        return ESP_FAIL;
    }

    rc = ble_gatts_add_svcs(s_gatt_svcs);
    if (rc != 0)
    {
        ESP_LOGE(TAG, "Failed to register telemetry service: rc=%d", rc);
        return ESP_FAIL;
    }

    BaseType_t ok = xTaskCreate(ble_telemetry_notify_task, "ble_telemetry_notify",
                                 BLE_TELEMETRY_NOTIFY_TASK_STACK_SIZE, NULL,
                                 BLE_TELEMETRY_NOTIFY_TASK_PRIORITY, NULL);
    if (ok != pdPASS)
    {
        ESP_LOGE(TAG, "Failed to create telemetry notify task.");
        return ESP_ERR_NO_MEM;
    }

    return ESP_OK;
}

void ble_telemetry_service_on_connect(uint16_t conn_handle)
{
    s_conn_handle = conn_handle;
}

void ble_telemetry_service_on_disconnect(void)
{
    s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
    s_notify_enabled = false;
}

void ble_telemetry_service_on_subscribe(const struct ble_gap_event *event)
{
    if (event->subscribe.attr_handle == s_telemetry_val_handle)
    {
        s_notify_enabled = event->subscribe.cur_notify;
        ESP_LOGI(TAG, "Telemetry notifications %s", s_notify_enabled ? "enabled" : "disabled");
    }
}
