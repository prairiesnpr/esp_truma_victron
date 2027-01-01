#include "app_config.h"

#include <string.h>
#include <stdlib.h>
#include <math.h>
#include <time.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_log.h"
#include "sdkconfig.h"

static const char *TAG = "app_cfg";
static const char *NVS_NS = "truma_cfg";

static app_config_t s_cfg;
static SemaphoreHandle_t s_mtx;

static void apply_timezone(const char *tz)
{
    if (tz && tz[0]) {
        setenv("TZ", tz, 1);
        tzset();
    }
}

static void set_defaults(app_config_t *c)
{
    memset(c, 0, sizeof(*c));
    c->last_room_target_c = 20;
    c->electric_target_mode = ELEC_MODE_MIX2;
    c->clock_sync_enable = true;
    c->gx_mode = GX_MODE_SHELLY;
    c->demo_mode = false;
    c->freeze_risk_c = 5.0f;
    c->freezing_c = 0.0f;
    c->heater_diesel = false;
    c->notify_mask = 0x1FF;
    c->room_timeout_min = 60;
    c->room_tolerance_c = 1.0f;
    strlcpy(c->tz_posix, CONFIG_BRIDGE_DEFAULT_TZ, sizeof(c->tz_posix));
}

esp_err_t app_config_init(void)
{
    if (!s_mtx) s_mtx = xSemaphoreCreateMutex();
    set_defaults(&s_cfg);

    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NS, NVS_READONLY, &h);
    if (err == ESP_OK) {
        uint8_t u8 = 0;
        if (nvs_get_u8(h, "room_c", &u8) == ESP_OK && u8 >= 5 && u8 <= 30) {
            s_cfg.last_room_target_c = u8;
        }
        if (nvs_get_u8(h, "elec_mode", &u8) == ESP_OK && u8 <= ELEC_MODE_EL2) {
            s_cfg.electric_target_mode = u8;
        }
        if (nvs_get_u8(h, "temp_f", &u8) == ESP_OK) {
            s_cfg.temp_fahrenheit = (u8 != 0);
        }
        if (nvs_get_u8(h, "clk_12h", &u8) == ESP_OK) {
            s_cfg.clock_12h = (u8 == 1);
        }
        if (nvs_get_u8(h, "clk_sync", &u8) == ESP_OK) {
            s_cfg.clock_sync_enable = (u8 != 0);
        }
        if (nvs_get_u8(h, "gx_mode", &u8) == ESP_OK && u8 <= GX_MODE_DBUS) {
            s_cfg.gx_mode = u8;
        }
        if (nvs_get_u8(h, "demo_mode", &u8) == ESP_OK) {
            s_cfg.demo_mode = (u8 != 0);
        }
        int32_t ti;
        if (nvs_get_i32(h, "freeze_risk", &ti) == ESP_OK && ti >= -2000 && ti <= 2000)
            s_cfg.freeze_risk_c = ti / 100.0f;
        if (nvs_get_i32(h, "freezing", &ti) == ESP_OK && ti >= -3000 && ti <= 2000)
            s_cfg.freezing_c = ti / 100.0f;
        if (nvs_get_u8(h, "diesel", &u8) == ESP_OK) s_cfg.heater_diesel = (u8 != 0);
        if (nvs_get_u8(h, "notify_mask", &u8) == ESP_OK) s_cfg.notify_mask = u8 | (1U << 8);
        if (nvs_get_u8(h, "n_room_late", &u8) == ESP_OK) {
            if (u8) s_cfg.notify_mask |= (1U << 8);
            else s_cfg.notify_mask &= ~(1U << 8);
        }
        if (nvs_get_i32(h, "room_timeout", &ti) == ESP_OK && ti >= 1 && ti <= 1440)
            s_cfg.room_timeout_min = (uint16_t)ti;
        if (nvs_get_i32(h, "room_tol", &ti) == ESP_OK && ti >= 10 && ti <= 2000)
            s_cfg.room_tolerance_c = ti / 100.0f;
        size_t len = sizeof(s_cfg.tz_posix);
        nvs_get_str(h, "tz", s_cfg.tz_posix, &len);
        len = sizeof(s_cfg.wifi_ssid);
        nvs_get_str(h, "ssid", s_cfg.wifi_ssid, &len);
        len = sizeof(s_cfg.wifi_pass);
        nvs_get_str(h, "pass", s_cfg.wifi_pass, &len);
        len = sizeof(s_cfg.idealled_target);
        nvs_get_str(h, "led_tgt", s_cfg.idealled_target, &len);
        nvs_close(h);
    } else if (err != ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGW(TAG, "nvs_open read failed: %s", esp_err_to_name(err));
    }

    if (!s_cfg.tz_posix[0]) strlcpy(s_cfg.tz_posix, CONFIG_BRIDGE_DEFAULT_TZ, sizeof(s_cfg.tz_posix));
    apply_timezone(s_cfg.tz_posix);
    ESP_LOGI(TAG, "Config loaded: last_room=%uC elec=%s gx=%s demo=%d clk_sync=%d tz=%s",
             s_cfg.last_room_target_c,
             app_config_elec_mode_name(s_cfg.electric_target_mode),
             app_config_gx_mode_name(s_cfg.gx_mode),
             s_cfg.demo_mode ? 1 : 0,
             s_cfg.clock_sync_enable ? 1 : 0,
             s_cfg.tz_posix);
    return ESP_OK;
}

void app_config_get(app_config_t *out)
{
    if (!out) return;
    if (s_mtx && xSemaphoreTake(s_mtx, pdMS_TO_TICKS(100)) == pdTRUE) {
        *out = s_cfg;
        xSemaphoreGive(s_mtx);
    } else {
        *out = s_cfg;
    }
}

esp_err_t app_config_save(const app_config_t *cfg)
{
    if (!cfg) return ESP_ERR_INVALID_ARG;
    app_config_t c = *cfg;
    if (c.last_room_target_c < 5) c.last_room_target_c = 5;
    if (c.last_room_target_c > 30) c.last_room_target_c = 30;
    if (c.electric_target_mode > ELEC_MODE_EL2) c.electric_target_mode = ELEC_MODE_MIX2;
    if (c.gx_mode > GX_MODE_DBUS) c.gx_mode = GX_MODE_SHELLY;
    if (!c.tz_posix[0]) strlcpy(c.tz_posix, CONFIG_BRIDGE_DEFAULT_TZ, sizeof(c.tz_posix));

    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;

    nvs_set_u8(h, "room_c", c.last_room_target_c);
    nvs_set_u8(h, "elec_mode", c.electric_target_mode);
    nvs_set_u8(h, "temp_f", c.temp_fahrenheit ? 1 : 0);
    nvs_set_u8(h, "clk_12h", c.clock_12h ? 1 : 0);
    nvs_set_u8(h, "clk_sync", c.clock_sync_enable ? 1 : 0);
    nvs_set_u8(h, "gx_mode", c.gx_mode);
    nvs_set_u8(h, "demo_mode", c.demo_mode ? 1 : 0);
    nvs_set_i32(h, "freeze_risk", (int32_t)lroundf(c.freeze_risk_c * 100.0f));
    nvs_set_i32(h, "freezing", (int32_t)lroundf(c.freezing_c * 100.0f));
    nvs_set_u8(h, "diesel", c.heater_diesel ? 1 : 0);
    nvs_set_u8(h, "notify_mask", (uint8_t)c.notify_mask);
    nvs_set_u8(h, "n_room_late", (c.notify_mask & (1U << 8)) ? 1 : 0);
    nvs_set_i32(h, "room_timeout", c.room_timeout_min);
    nvs_set_i32(h, "room_tol", (int32_t)lroundf(c.room_tolerance_c * 100.0f));
    nvs_set_str(h, "tz", c.tz_posix);
    nvs_set_str(h, "ssid", c.wifi_ssid);
    nvs_set_str(h, "pass", c.wifi_pass);
    nvs_set_str(h, "led_tgt", c.idealled_target);
    err = nvs_commit(h);
    nvs_close(h);

    if (err == ESP_OK && s_mtx && xSemaphoreTake(s_mtx, pdMS_TO_TICKS(100)) == pdTRUE) {
        s_cfg = c;
        xSemaphoreGive(s_mtx);
        apply_timezone(c.tz_posix);
    }
    return err;
}

esp_err_t app_config_set_last_room_target(uint8_t temp_c)
{
    if (temp_c < 5 || temp_c > 30) return ESP_ERR_INVALID_ARG;
    app_config_t c;
    app_config_get(&c);
    if (c.last_room_target_c == temp_c) return ESP_OK;
    c.last_room_target_c = temp_c;
    return app_config_save(&c);
}

const char *app_config_elec_mode_name(uint8_t mode)
{
    switch (mode) {
        case ELEC_MODE_MIX1: return "Mix 1 (900W)";
        case ELEC_MODE_MIX2: return "Mix 2 (1800W)";
        case ELEC_MODE_EL1:  return "EL 1 (900W)";
        case ELEC_MODE_EL2:  return "EL 2 (1800W)";
        default:             return "Mix 2 (1800W)";
    }
}

const char *app_config_gx_mode_name(uint8_t mode)
{
    return (mode == GX_MODE_DBUS) ? "dbus" : "shelly";
}

bool app_config_is_dbus_mode(void)
{
    return s_cfg.gx_mode == GX_MODE_DBUS;
}

bool app_config_is_demo_mode(void)
{
    return s_cfg.demo_mode;
}

bool app_config_is_heater_diesel(void)
{
    return s_cfg.heater_diesel;
}
