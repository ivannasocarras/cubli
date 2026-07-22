/*
NimBLE bring-up: starts the BLE host stack, registers the telemetry
GATT service (ble_telemetry_service.c), and advertises as a
connectable peripheral so a phone can find, connect to, and subscribe
to telemetry from this board. Also routes GAP connect/disconnect/
subscribe events to the telemetry service so it knows who to notify.
*/

#include "ble_manager.h"

#include <string.h>

#include "ble_telemetry_service.h"

#include "esp_log.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

static const char *TAG = "BLE_MANAGER";

static uint8_t s_own_addr_type;

static int ble_manager_gap_event(struct ble_gap_event *event, void *arg);

// Enables undirected connectable advertising, broadcasting the
// device name so it shows up by name in a phone's BLE scanner.
static void ble_manager_advertise(void)
{
    struct ble_hs_adv_fields fields;
    memset(&fields, 0, sizeof(fields));

    // General discoverable, BLE-only (no classic Bluetooth).
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;

    fields.tx_pwr_lvl_is_present = 1;
    fields.tx_pwr_lvl = BLE_HS_ADV_TX_PWR_LVL_AUTO;

    fields.name = (uint8_t *)ble_svc_gap_device_name();
    fields.name_len = strlen((const char *)fields.name);
    fields.name_is_complete = 1;

    int rc = ble_gap_adv_set_fields(&fields);
    if (rc != 0)
    {
        ESP_LOGE(TAG, "Failed to set advertisement fields: rc=%d", rc);
        return;
    }

    struct ble_gap_adv_params adv_params;
    memset(&adv_params, 0, sizeof(adv_params));
    adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;
    adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;

    rc = ble_gap_adv_start(s_own_addr_type, NULL, BLE_HS_FOREVER,
                            &adv_params, ble_manager_gap_event, NULL);
    if (rc != 0)
    {
        ESP_LOGE(TAG, "Failed to start advertising: rc=%d", rc);
    }
}

// Handles connect/disconnect notifications. Advertising stops once a
// central connects, so it needs to be restarted on disconnect (or on
// a failed connection attempt) to stay discoverable.
static int ble_manager_gap_event(struct ble_gap_event *event, void *arg)
{
    switch (event->type)
    {
    case BLE_GAP_EVENT_CONNECT:
        ESP_LOGI(TAG, "Connection %s; status=%d",
                 event->connect.status == 0 ? "established" : "failed",
                 event->connect.status);
        if (event->connect.status == 0)
        {
            ble_telemetry_service_on_connect(event->connect.conn_handle);
        }
        else
        {
            ble_manager_advertise();
        }
        return 0;

    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGI(TAG, "Disconnected; reason=%d", event->disconnect.reason);
        ble_telemetry_service_on_disconnect();
        ble_manager_advertise();
        return 0;

    case BLE_GAP_EVENT_SUBSCRIBE:
        ble_telemetry_service_on_subscribe(event);
        return 0;

    case BLE_GAP_EVENT_ADV_COMPLETE:
        ble_manager_advertise();
        return 0;

    default:
        return 0;
    }
}

static void ble_manager_on_reset(int reason)
{
    ESP_LOGE(TAG, "NimBLE stack reset; reason=%d", reason);
}

// Runs once the NimBLE host and controller have synced up - this is
// the earliest point it's valid to touch the BLE address or start
// advertising.
static void ble_manager_on_sync(void)
{
    int rc = ble_hs_util_ensure_addr(0);
    if (rc != 0)
    {
        ESP_LOGE(TAG, "Failed to ensure BLE address: rc=%d", rc);
        return;
    }

    rc = ble_hs_id_infer_auto(0, &s_own_addr_type);
    if (rc != 0)
    {
        ESP_LOGE(TAG, "Failed to infer BLE address type: rc=%d", rc);
        return;
    }

    ESP_LOGI(TAG, "NimBLE synced, advertising as \"%s\".", BLE_DEVICE_NAME);
    ble_manager_advertise();
}

// Runs the NimBLE host on its own FreeRTOS task; returns only when
// nimble_port_stop() is called (not used here - runs forever).
static void ble_manager_host_task(void *param)
{
    nimble_port_run();
    nimble_port_freertos_deinit();
}

esp_err_t ble_manager_init(void)
{
    esp_err_t ret = nimble_port_init();
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to init NimBLE port: %s", esp_err_to_name(ret));
        return ret;
    }

    ble_hs_cfg.reset_cb = ble_manager_on_reset;
    ble_hs_cfg.sync_cb  = ble_manager_on_sync;

    ble_svc_gap_init();
    ble_svc_gatt_init();

    ret = ble_telemetry_service_init();
    if (ret != ESP_OK)
    {
        return ret;
    }

    int rc = ble_svc_gap_device_name_set(BLE_DEVICE_NAME);
    if (rc != 0)
    {
        ESP_LOGE(TAG, "Failed to set device name: rc=%d", rc);
        return ESP_FAIL;
    }

    nimble_port_freertos_init(ble_manager_host_task);

    return ESP_OK;
}
