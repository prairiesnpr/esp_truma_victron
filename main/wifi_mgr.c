/*
 * WiFi transport (ESP32-S3): STA with automatic AP fallback ("Truma-Bridge-XXXX"
 * at 192.168.4.1), descriptive DHCP hostname "truma-bridge", and SNTP time sync.
 */
#include "net_mgr.h"
#include "app_config.h"
#include "event_log.h"

#include <string.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_event.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_mac.h"
#include "esp_log.h"
#include "esp_sntp.h"

static const char *TAG = "wifi_mgr";

#define BIT_STA_GOT_IP  BIT0
#define BIT_RECONNECT   BIT1

static EventGroupHandle_t s_ev;
static esp_netif_t *s_sta_netif;
static esp_netif_t *s_ap_netif;
static volatile bool s_connected;
static volatile bool s_ap_mode;
static bool s_sntp_started;
static char s_ip_str[20] = "0.0.0.0";
static char s_ssid_desc[48] = "WiFi (disconnected)";
static int s_retry_count;

static void start_sntp_once(void)
{
    if (s_sntp_started) return;
    s_sntp_started = true;
    esp_sntp_setoperatingmode(ESP_SNTP_OPMODE_POLL);
    esp_sntp_setservername(0, "pool.ntp.org");
    esp_sntp_setservername(1, "time.cloudflare.com");
    esp_sntp_init();
    event_log_add("NTP", "SNTP client started");
}

static void start_ap_fallback(void)
{
    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP);
    wifi_config_t ap = {0};
    snprintf((char *)ap.ap.ssid, sizeof(ap.ap.ssid), "Truma-Bridge-%02X%02X", mac[4], mac[5]);
    ap.ap.ssid_len = (uint8_t)strlen((char *)ap.ap.ssid);
    ap.ap.channel = 6;
    ap.ap.max_connection = 4;
    ap.ap.authmode = WIFI_AUTH_OPEN;

    esp_wifi_set_mode(WIFI_MODE_APSTA);
    esp_wifi_set_config(WIFI_IF_AP, &ap);
    s_ap_mode = true;
    strlcpy(s_ip_str, "192.168.4.1", sizeof(s_ip_str));
    snprintf(s_ssid_desc, sizeof(s_ssid_desc), "AP: %s", (char *)ap.ap.ssid);
    event_log_add("WIFI", "Fallback AP active: %s (192.168.4.1)", (char *)ap.ap.ssid);
}

static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        s_connected = false;
        s_retry_count++;
        if (s_retry_count <= 5) {
            esp_wifi_connect();
        } else if (!s_ap_mode) {
            start_ap_fallback();
        }
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *ev = (ip_event_got_ip_t *)data;
        snprintf(s_ip_str, sizeof(s_ip_str), IPSTR, IP2STR(&ev->ip_info.ip));
        s_connected = true;
        s_retry_count = 0;
        if (s_ap_mode) {
            esp_wifi_set_mode(WIFI_MODE_STA);
            s_ap_mode = false;
        }
        app_config_t cfg;
        app_config_get(&cfg);
        snprintf(s_ssid_desc, sizeof(s_ssid_desc), "WiFi: %s", cfg.wifi_ssid);
        event_log_add("WIFI", "Connected to %s, IP %s", cfg.wifi_ssid, s_ip_str);
        start_sntp_once();
        xEventGroupSetBits(s_ev, BIT_STA_GOT_IP);
    }
}

static void wifi_mgr_task(void *arg)
{
    (void)arg;
    for (;;) {
        app_config_t cfg;
        app_config_get(&cfg);

        if (cfg.wifi_ssid[0]) {
            wifi_config_t sta = {0};
            strlcpy((char *)sta.sta.ssid, cfg.wifi_ssid, sizeof(sta.sta.ssid));
            strlcpy((char *)sta.sta.password, cfg.wifi_pass, sizeof(sta.sta.password));
            sta.sta.threshold.authmode = cfg.wifi_pass[0] ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
            s_retry_count = 0;
            esp_wifi_set_mode(s_ap_mode ? WIFI_MODE_APSTA : WIFI_MODE_STA);
            esp_wifi_set_config(WIFI_IF_STA, &sta);
            esp_wifi_connect();
            event_log_add("WIFI", "Connecting to SSID '%s'...", cfg.wifi_ssid);
        } else if (!s_ap_mode) {
            start_ap_fallback();
        }

        /* Wait for reconnect trigger or retry periodically if in AP fallback with SSID set */
        EventBits_t bits = xEventGroupWaitBits(s_ev, BIT_RECONNECT, pdTRUE, pdFALSE, pdMS_TO_TICKS(60000));
        if (!(bits & BIT_RECONNECT) && s_connected) {
            continue;
        }
    }
}

esp_err_t net_mgr_start(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    s_ev = xEventGroupCreate();

    s_sta_netif = esp_netif_create_default_wifi_sta();
    s_ap_netif = esp_netif_create_default_wifi_ap();
    esp_netif_set_hostname(s_sta_netif, "truma-bridge");
    esp_netif_set_hostname(s_ap_netif, "truma-bridge");

    wifi_init_config_t init_cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init_cfg));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_MIN_MODEM));

    ESP_LOGI(TAG, "WiFi transport initialized (hostname: truma-bridge)");
    xTaskCreate(wifi_mgr_task, "wifi_mgr", 4096, NULL, 4, NULL);
    return ESP_OK;
}

bool net_mgr_is_connected(void) { return s_connected; }
bool net_mgr_is_ap_mode(void) { return s_ap_mode; }

void net_mgr_get_ip(char *out, size_t out_size)
{
    strlcpy(out, s_ip_str, out_size);
}

void net_mgr_get_transport_desc(char *out, size_t out_size)
{
    strlcpy(out, s_ssid_desc, out_size);
}

esp_netif_t *net_mgr_get_netif(void)
{
    return s_ap_mode && !s_connected ? s_ap_netif : s_sta_netif;
}

void net_mgr_trigger_reconnect(void)
{
    if (s_ev) {
        esp_wifi_disconnect();
        xEventGroupSetBits(s_ev, BIT_RECONNECT);
    }
}
