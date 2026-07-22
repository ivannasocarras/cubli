/*
WiFi bring-up: connects to the home network configured via menuconfig
so the phone app can reach the board over the LAN (see
ws_telemetry_server.c for what is actually served). Publishes the board
as "cubli.local" via mDNS and logs the assigned IP so the app has two
ways to find it. Reconnects forever if the link drops - the board never
gives up on WiFi, matching how BLE re-advertises after a disconnect.
*/

#include "wifi_manager.h"

#include <string.h>

#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "mdns.h"
#include "sdkconfig.h"

static const char *TAG = "WIFI_MANAGER";

static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                                int32_t event_id, void *event_data)
{
    (void)arg;

    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START)
    {
        esp_wifi_connect();
    }
    else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED)
    {
        ESP_LOGW(TAG, "Disconnected from \"%s\" - retrying.", CONFIG_CUBLI_WIFI_SSID);
        esp_wifi_connect();
    }
    else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP)
    {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        ESP_LOGI(TAG, "Connected to \"%s\" - reachable at ws://" IPSTR "/ws (or ws://%s.local/ws).",
                 CONFIG_CUBLI_WIFI_SSID, IP2STR(&event->ip_info.ip), WIFI_MDNS_HOSTNAME);
    }
}

// Announces the board as cubli.local so the app can connect without
// the user hunting for the DHCP-assigned IP in the serial monitor.
static void init_mdns(void)
{
    esp_err_t ret = mdns_init();
    if (ret != ESP_OK)
    {
        ESP_LOGW(TAG, "mDNS init failed (%s) - connect by IP instead of %s.local.",
                 esp_err_to_name(ret), WIFI_MDNS_HOSTNAME);
        return;
    }

    mdns_hostname_set(WIFI_MDNS_HOSTNAME);
    mdns_service_add(NULL, "_cubli-ws", "_tcp", 80, NULL, 0);
}

esp_err_t wifi_manager_init(void)
{
    if (strlen(CONFIG_CUBLI_WIFI_SSID) == 0)
    {
        ESP_LOGW(TAG, "No WiFi SSID configured - set it via: idf.py menuconfig -> Cubli configuration.");
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t ret = esp_netif_init();
    if (ret != ESP_OK)
    {
        return ret;
    }

    ret = esp_event_loop_create_default();
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) // INVALID_STATE = already created
    {
        return ret;
    }

    if (esp_netif_create_default_wifi_sta() == NULL)
    {
        return ESP_FAIL;
    }

    wifi_init_config_t init_cfg = WIFI_INIT_CONFIG_DEFAULT();
    ret = esp_wifi_init(&init_cfg);
    if (ret != ESP_OK)
    {
        return ret;
    }

    ret = esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event_handler, NULL);
    if (ret != ESP_OK)
    {
        return ret;
    }
    ret = esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event_handler, NULL);
    if (ret != ESP_OK)
    {
        return ret;
    }

    wifi_config_t wifi_cfg = {
        .sta = {
            // Accept open networks too - auth mode is whatever the AP
            // offers; WPA2 password is simply ignored on open APs.
            .threshold.authmode = strlen(CONFIG_CUBLI_WIFI_PASSWORD) > 0
                                      ? WIFI_AUTH_WPA2_PSK
                                      : WIFI_AUTH_OPEN,
        },
    };
    strlcpy((char *)wifi_cfg.sta.ssid, CONFIG_CUBLI_WIFI_SSID, sizeof(wifi_cfg.sta.ssid));
    strlcpy((char *)wifi_cfg.sta.password, CONFIG_CUBLI_WIFI_PASSWORD, sizeof(wifi_cfg.sta.password));

    ret = esp_wifi_set_mode(WIFI_MODE_STA);
    if (ret != ESP_OK)
    {
        return ret;
    }

    ret = esp_wifi_set_config(WIFI_IF_STA, &wifi_cfg);
    if (ret != ESP_OK)
    {
        return ret;
    }

    ret = esp_wifi_start();
    if (ret != ESP_OK)
    {
        return ret;
    }

    init_mdns();

    return ESP_OK;
}
