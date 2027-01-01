#include "storage_sleep.h"

#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/rtc_io.h"
#include "esp_sleep.h"
#include "esp_timer.h"
#include "esp_ota_ops.h"
#include "esp_log.h"
#include "nvs.h"
#include "sdkconfig.h"

#include "app_config.h"
#include "event_log.h"
#include "truma_lin.h"
#if CONFIG_BRIDGE_ENABLE_IDEALLED
#include "idealled_ble.h"
#endif

static const char *TAG = "sleep";

#define LIN_DEAD_BEFORE_SLEEP_MS   (10LL * 60 * 1000)
#define WAKE_RECHECK_MS            (30LL * 1000)
#define TIMER_WAKE_MIN             15
#define MIN_AWAKE_AFTER_BOOT_MS    (20LL * 1000)  /* let USB/HTTP come up and the app be confirmed */
#define NVS_NS   "truma_cfg"
#define NVS_KEY  "sleep_en"

static const char *s_wake_reason = "power on";
static bool s_woke_from_sleep = false;
static volatile bool s_ota_active = false;
static volatile int64_t s_sleep_in_s = -1;
static volatile int64_t s_lin_dead_s = 0;
static bool s_enabled = true;
static bool s_rx_wake_armed = false;

static int64_t now_ms(void) { return esp_timer_get_time() / 1000; }

bool storage_sleep_enabled(void) { return s_enabled; }

void storage_sleep_boot_init(void)
{
#if CONFIG_TRUMA_LIN_ENABLE_GPIO >= 0
    /* Undo a hold left from before deep sleep, then drive CS high (normal mode). */
    gpio_deep_sleep_hold_dis();
    gpio_hold_dis((gpio_num_t)CONFIG_TRUMA_LIN_ENABLE_GPIO);
#endif
    esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();
    switch (cause) {
    case ESP_SLEEP_WAKEUP_TIMER:
        s_wake_reason = "timer";
        s_woke_from_sleep = true;
        break;
    case ESP_SLEEP_WAKEUP_EXT0:
    case ESP_SLEEP_WAKEUP_EXT1:
    case ESP_SLEEP_WAKEUP_GPIO:
        s_wake_reason = "lin rx";
        s_woke_from_sleep = true;
        break;
    case ESP_SLEEP_WAKEUP_UNDEFINED:
    default:
        s_wake_reason = "power on or reset";
        break;
    }

    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        uint8_t v = 1;
        if (nvs_get_u8(h, NVS_KEY, &v) == ESP_OK) s_enabled = (v != 0);
        nvs_close(h);
    }
}

void storage_sleep_set_enabled(bool en)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, NVS_KEY, en ? 1 : 0);
        nvs_commit(h);
        nvs_close(h);
    }
    s_enabled = en;
    event_log_add("PWR", "Storage sleep %s", en ? "enabled" : "disabled");
}

void storage_sleep_ota_active(bool active) { s_ota_active = active; }

static bool app_pending_verify(void)
{
    const esp_partition_t *run = esp_ota_get_running_partition();
    esp_ota_img_states_t st;
    if (run && esp_ota_get_state_partition(run, &st) == ESP_OK) {
        return st == ESP_OTA_IMG_PENDING_VERIFY;
    }
    return false;
}

static void enter_deep_sleep(void)
{
#if CONFIG_BRIDGE_ENABLE_IDEALLED
    idealled_ble_save(true);
#endif

    int rx_level = gpio_get_level((gpio_num_t)CONFIG_TRUMA_LIN_RX_GPIO);
    s_rx_wake_armed = (rx_level == 1);

    event_log_add("PWR", "Storage sleep: LIN dead %lld s; deep sleep, wake on %s or in %d min",
                  (long long)s_lin_dead_s, s_rx_wake_armed ? "LIN RX" : "timer only (RX already low)",
                  TIMER_WAKE_MIN);
    ESP_LOGI(TAG, "Entering deep sleep");
    vTaskDelay(pdMS_TO_TICKS(300)); /* let logs and HTTP replies flush */

#if CONFIG_TRUMA_LIN_ENABLE_GPIO >= 0
    /* MCP2004A CS low = power-down. It returns to Ready (receiver on) on LIN
     * activity, and CS is driven high again at the next boot. */
    gpio_set_level((gpio_num_t)CONFIG_TRUMA_LIN_ENABLE_GPIO, 0);
    gpio_hold_en((gpio_num_t)CONFIG_TRUMA_LIN_ENABLE_GPIO);
    gpio_deep_sleep_hold_en();
#endif

    esp_sleep_enable_timer_wakeup((uint64_t)TIMER_WAKE_MIN * 60ULL * 1000000ULL);
    if (s_rx_wake_armed) {
        /* LIN idles recessive (high); a break or start bit pulls RXD low. */
        gpio_set_direction((gpio_num_t)CONFIG_TRUMA_LIN_RX_GPIO, GPIO_MODE_INPUT);
        gpio_pullup_en((gpio_num_t)CONFIG_TRUMA_LIN_RX_GPIO);
        rtc_gpio_pullup_en((gpio_num_t)CONFIG_TRUMA_LIN_RX_GPIO);
        rtc_gpio_pulldown_dis((gpio_num_t)CONFIG_TRUMA_LIN_RX_GPIO);
        esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_PERIPH, ESP_PD_OPTION_ON);
        esp_sleep_enable_ext0_wakeup((gpio_num_t)CONFIG_TRUMA_LIN_RX_GPIO, 0);
    }
    esp_deep_sleep_start();
}

static void sleep_task(void *arg)
{
    (void)arg;
    const int64_t boot_ms = now_ms();
    int64_t dead_since_ms = boot_ms; /* no frame yet: dead since boot */
    bool seen_alive = false;
    int64_t last_log_ms = 0;

    event_log_add("PWR", "Wake reason: %s; storage sleep %s", s_wake_reason, s_enabled ? "enabled" : "disabled");

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        truma_state_t st;
        truma_lin_get_state(&st);
        int64_t now = now_ms();

        if (st.lin_alive) {
            seen_alive = true;
            dead_since_ms = st.last_rx_ms > 0 ? st.last_rx_ms : now;
        } else if (seen_alive && st.last_rx_ms > 0) {
            dead_since_ms = st.last_rx_ms;
        }
        int64_t dead_ms = st.lin_alive ? 0 : now - dead_since_ms;
        if (dead_ms < 0) dead_ms = 0;
        s_lin_dead_s = dead_ms / 1000;

        /* After a deep-sleep wake, only a 30 s LIN check is needed. */
        int64_t need_dead_ms = (s_woke_from_sleep && !seen_alive) ? WAKE_RECHECK_MS : LIN_DEAD_BEFORE_SLEEP_MS;

        bool blocked = !s_enabled || app_config_is_demo_mode() || st.lin_alive || s_ota_active ||
                       st.heater_update_pending || st.clock_update_pending ||
                       app_pending_verify() ||
                       (now - boot_ms) < MIN_AWAKE_AFTER_BOOT_MS;

        if (blocked) {
            s_sleep_in_s = -1;
            continue;
        }
        int64_t left_ms = need_dead_ms - dead_ms;
        s_sleep_in_s = left_ms > 0 ? (left_ms + 999) / 1000 : 0;
        if (left_ms > 0) {
            if (now - last_log_ms > 120000) {
                last_log_ms = now;
                ESP_LOGI(TAG, "LIN dead %lld s, sleep in %lld s", (long long)s_lin_dead_s, (long long)s_sleep_in_s);
            }
            continue;
        }
        /* Re-check right before sleeping. */
        truma_lin_get_state(&st);
        if (st.lin_alive || st.heater_update_pending || !s_enabled || app_config_is_demo_mode() || s_ota_active) continue;
        enter_deep_sleep();
    }
}

void storage_sleep_start(void)
{
    xTaskCreate(sleep_task, "storage_sleep", 4096, NULL, 3, NULL);
}

void storage_sleep_add_json(cJSON *o)
{
    if (!o) return;
    cJSON_AddNumberToObject(o, "lin_dead_s", (double)s_lin_dead_s);
    cJSON_AddBoolToObject(o, "sleep_enabled", s_enabled);
    cJSON_AddStringToObject(o, "last_wake_reason", s_wake_reason);
    if (s_sleep_in_s >= 0) cJSON_AddNumberToObject(o, "sleep_in_s", (double)s_sleep_in_s);
    else cJSON_AddNullToObject(o, "sleep_in_s");
    cJSON_AddBoolToObject(o, "ota_pending_verify", app_pending_verify());
    cJSON_AddNumberToObject(o, "lin_rx_level", gpio_get_level((gpio_num_t)CONFIG_TRUMA_LIN_RX_GPIO));
}
