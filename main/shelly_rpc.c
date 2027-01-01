/*
 * Shelly Gen2+ RPC + WebSocket + mDNS Emulator for Victron Venus OS dbus-shelly
 *
 * Compatible with both:
 *   - Venus OS v3.87 (dbus-shelly 2.19): switch:0..N + light:0 + rgb:0
 *   - Venus OS v3.90 beta (dbus-shelly 2.22+): adds temperature:100 & temperature:101
 *     via Shelly.GetComponents with non-overlapping component IDs.
 */
#include "diagnostics.h"
#include "shelly_rpc.h"
#include "app_config.h"
#include "net_mgr.h"
#include "event_log.h"
#if CONFIG_BRIDGE_ENABLE_IDEALLED
#include "idealled_ble.h"
#endif

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_timer.h"
#include "esp_event.h"
#include "sdkconfig.h"
#include "cJSON.h"
#include "mdns.h"
#include "lwip/sockets.h"

static const char *TAG = "shelly_rpc";

#define SHELLY_MODEL       "SPSW-004PE16EU"
#define SHELLY_APP         "Pro4PM"
#define SHELLY_FW_ID       "20240625-120000/1.3.0-truma"
#define SHELLY_VER         "1.3.0"
#define SHELLY_MAX_WS      4
#define SHELLY_COMPONENTS_PAGE 10
#define SHELLY_NAME_LEN    32

#if CONFIG_BRIDGE_ENABLE_IDEALLED
#define SHELLY_NUM_SWITCH  7
/* Venus OS 3.87 dbus-shelly probes switch-kind components (Switch, Light, RGBW, RGB, CCT)
 * by id and treats every id as one channel shared by those types. light:0 collided with
 * switch:0 (Truma Heat failed to start) and rgb:0 was never reached. Give them ids past
 * the last switch so each gets its own channel. */
#define SHELLY_RGB_ID      7
#define SHELLY_LIGHT_ID    8
#define SHELLY_LIGHT_KEY   "8"
/* Extra switches continue after light:8 so ids stay contiguous (dbus-shelly stops
 * probing at the first id that answers nothing) and 0..8 keep their channels. */
#define SHELLY_EXTRA_FIRST 9
#define SHELLY_EXTRA_LAST  20
#define SW_BOOST      9
#define SW_MIX1       10
#define SW_MIX2       11
#define SW_EL1        12
#define SW_EL2        13
#define SW_VENT       14
#define SW_ERROR      15
#define SW_HEATING    16
#define SW_AT_TEMP    17
#define SW_IDLE       18
#define SW_ON_GAS     19
#define SW_ON_ELEC    20
#else
#define SHELLY_NUM_SWITCH  5
#define SHELLY_LIGHT_ID    0
#define SHELLY_LIGHT_KEY   "0"
#endif

#define RPC_ERR_NOT_FOUND  404
#define RPC_ERR_BAD_REQ    -103
#define RPC_ERR_BAD_ARGS   -105

static httpd_handle_t s_server;
static volatile bool s_mdns_usb_ok = false;
static volatile bool s_shelly_enabled = true;
static bool s_mdns_shelly_added = false;
static bool s_mdns_inited = false;
static SemaphoreHandle_t s_mtx;
static SemaphoreHandle_t s_ws_send_mtx;
static SemaphoreHandle_t s_notify_sem;
static char s_mac_hex[13];
static char s_mac_lower[13];
static char s_dev_id[36];

static char s_sw_names[SHELLY_NUM_SWITCH][SHELLY_NAME_LEN] = {
    "Truma Heat",
    "Truma Water Eco",
    "Truma Water Hot",
    "Truma Fan High",
    "Truma Gas",
#if CONFIG_BRIDGE_ENABLE_IDEALLED
    "Fairy Lights Christmas",
    "Fairy Lights",
#endif
};
#if CONFIG_BRIDGE_ENABLE_IDEALLED
static char s_extra_names[SHELLY_EXTRA_LAST - SHELLY_EXTRA_FIRST + 1][SHELLY_NAME_LEN] = {
    "Truma Water Boost",
    "Truma Mix 900W",
    "Truma Mix 1800W",
    "Truma Elec 900W",
    "Truma Elec 1800W",
    "Truma Vent",
    "Truma Error",
    "Truma Heating",
    "Truma At Temp",
    "Truma Idle",
    "Truma On Gas",
    "Truma On Electric",
};
#endif

#if CONFIG_BRIDGE_ENABLE_IDEALLED
#define SHELLY_SWITCH_SCAN_MAX (SHELLY_EXTRA_LAST + 1)
#else
#define SHELLY_SWITCH_SCAN_MAX SHELLY_NUM_SWITCH
#endif

static bool switch_id_valid(int id)
{
    if (id >= 0 && id < SHELLY_NUM_SWITCH) return true;
#if CONFIG_BRIDGE_ENABLE_IDEALLED
    if (id >= SHELLY_EXTRA_FIRST && id <= SHELLY_EXTRA_LAST) return true;
#endif
    return false;
}

static char *switch_name_slot(int id)
{
#if CONFIG_BRIDGE_ENABLE_IDEALLED
    if (id >= SHELLY_EXTRA_FIRST && id <= SHELLY_EXTRA_LAST) return s_extra_names[id - SHELLY_EXTRA_FIRST];
#endif
    return s_sw_names[id];
}

static char s_light_name[SHELLY_NAME_LEN] = "Truma Room Setpoint";
#if CONFIG_BRIDGE_ENABLE_IDEALLED
static char s_rgb_name[SHELLY_NAME_LEN] = "Fairy Lights Color";
#endif
static char s_temp_names[2][SHELLY_NAME_LEN] = {
    "Truma Room",
    "Truma Water",
};

static int s_ws_fds[SHELLY_MAX_WS];
static int s_ws_count;

/* ---------------------------------------------------------------- mapping */

/* Venus OS dbus-shelly always shows a dimmable output as 0-100 %. Report the room
 * setpoint as the temperature number in the chosen unit: C = 5..30, F = 41..86. */
static int temp_to_brightness(uint8_t temp_c)
{
    if (temp_c < 5) temp_c = 5;
    if (temp_c > 30) temp_c = 30;
    app_config_t cfg;
    app_config_get(&cfg);
    if (cfg.temp_fahrenheit) return (int)lroundf((float)temp_c * 9.0f / 5.0f + 32.0f);
    return (int)temp_c;
}

static uint8_t brightness_to_temp(int brightness)
{
    app_config_t cfg;
    app_config_get(&cfg);
    if (cfg.temp_fahrenheit) {
        if (brightness <= 41) return 5;
        if (brightness >= 86) return 30;
        return (uint8_t)lroundf(((float)brightness - 32.0f) * 5.0f / 9.0f);
    }
    if (brightness <= 5) return 5;
    if (brightness >= 30) return 30;
    return (uint8_t)brightness;
}

static bool switch_state_from_all(int id, const truma_state_t *st)
{
    switch (id) {
        case 0: return st->target_temp_room_c >= 5;
        case 1: return st->target_temp_water_c == TRUMA_WATER_ECO;
        case 2: return st->target_temp_water_c == TRUMA_WATER_HOT;
        case 3: return st->heating_mode == TRUMA_FAN_HIGH;
        case 4: return st->energy_mix == TRUMA_MIX_GAS;
#if CONFIG_BRIDGE_ENABLE_IDEALLED
        case 5: {
            idealled_state_t led;
            idealled_ble_get_state(&led);
            return led.power_on && led.christmas_mode;
        }
        case 6: {
            idealled_state_t led;
            idealled_ble_get_state(&led);
            return led.power_on;
        }
        case SW_BOOST: return st->target_temp_water_c == TRUMA_WATER_BOOST;
        case SW_MIX1:  return st->energy_mix == TRUMA_MIX_MIX && st->el_power_level_w < 1350;
        case SW_MIX2:  return st->energy_mix == TRUMA_MIX_MIX && st->el_power_level_w >= 1350;
        case SW_EL1:   return st->energy_mix == TRUMA_MIX_ELECTRICITY && st->el_power_level_w < 1350;
        case SW_EL2:   return st->energy_mix == TRUMA_MIX_ELECTRICITY && st->el_power_level_w >= 1350;
        case SW_VENT:  return st->target_temp_room_c < 5 && st->heating_mode != TRUMA_FAN_OFF;
        case SW_ERROR: return st->error_code != 0 || st->operating_status == 1;
        case SW_HEATING:
            return st->target_temp_room_c >= 5 && st->operating_status >= 4 &&
                   !(st->room_temp_valid && st->current_temp_room_c >= (float)st->target_temp_room_c);
        case SW_AT_TEMP:
            return st->target_temp_room_c >= 5 && st->room_temp_valid &&
                   st->current_temp_room_c >= (float)st->target_temp_room_c;
        case SW_IDLE:
            return st->target_temp_room_c < 5 && st->heating_mode == TRUMA_FAN_OFF;
        case SW_ON_GAS:
            return st->operating_status >= 4 &&
                   (st->energy_mix == TRUMA_MIX_GAS || st->energy_mix == TRUMA_MIX_MIX);
        case SW_ON_ELEC:
            return st->operating_status >= 4 &&
                   (st->energy_mix == TRUMA_MIX_ELECTRICITY || st->energy_mix == TRUMA_MIX_MIX);
#endif
        default: return false;
    }
}

/* ---------------------------------------------------------------- JSON builders */

static cJSON *device_info_json(bool for_http_shelly)
{
    cJSON *o = cJSON_CreateObject();
    cJSON_AddStringToObject(o, "name", "Truma Combi Bridge");
    cJSON_AddStringToObject(o, "id", s_dev_id);
    cJSON_AddStringToObject(o, "mac", s_mac_hex);
    cJSON_AddNumberToObject(o, "slot", 0);
    cJSON_AddStringToObject(o, "model", SHELLY_MODEL);
    cJSON_AddNumberToObject(o, "gen", 2);
    cJSON_AddStringToObject(o, "fw_id", SHELLY_FW_ID);
    cJSON_AddStringToObject(o, "ver", SHELLY_VER);
    cJSON_AddStringToObject(o, "app", SHELLY_APP);
    if (for_http_shelly) cJSON_AddBoolToObject(o, "auth", false);
    cJSON_AddBoolToObject(o, "auth_en", false);
    cJSON_AddStringToObject(o, "auth_domain", s_dev_id);
    if (!for_http_shelly) cJSON_AddStringToObject(o, "profile", "switch");
    return o;
}

static cJSON *switch_status_json(int id, const truma_state_t *st)
{
    cJSON *o = cJSON_CreateObject();
    cJSON_AddNumberToObject(o, "id", id);
    cJSON_AddStringToObject(o, "source", "init");
    cJSON_AddBoolToObject(o, "output", switch_state_from_all(id, st));
    return o;
}

static cJSON *switch_config_json(int id)
{
    cJSON *o = cJSON_CreateObject();
    cJSON_AddNumberToObject(o, "id", id);
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    cJSON_AddStringToObject(o, "name", switch_name_slot(id));
    xSemaphoreGive(s_mtx);
    cJSON_AddStringToObject(o, "in_mode", "detached");
    cJSON_AddStringToObject(o, "initial_state", "off");
    cJSON_AddBoolToObject(o, "auto_on", false);
    cJSON_AddBoolToObject(o, "auto_off", false);
    return o;
}

static cJSON *light_status_json(const truma_state_t *st)
{
    bool on = st->target_temp_room_c >= 5;
    app_config_t cfg;
    app_config_get(&cfg);
    int br = on ? temp_to_brightness(st->target_temp_room_c)
                : temp_to_brightness(cfg.last_room_target_c);

    cJSON *o = cJSON_CreateObject();
    cJSON_AddNumberToObject(o, "id", SHELLY_LIGHT_ID);
    cJSON_AddStringToObject(o, "source", "init");
    cJSON_AddBoolToObject(o, "output", on);
    cJSON_AddNumberToObject(o, "brightness", br);
    return o;
}

static cJSON *light_config_json(void)
{
    cJSON *o = cJSON_CreateObject();
    cJSON_AddNumberToObject(o, "id", SHELLY_LIGHT_ID);
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    cJSON_AddStringToObject(o, "name", s_light_name);
    xSemaphoreGive(s_mtx);
    cJSON_AddStringToObject(o, "in_mode", "dim");
    cJSON_AddStringToObject(o, "initial_state", "off");
    cJSON_AddBoolToObject(o, "auto_on", false);
    cJSON_AddBoolToObject(o, "auto_off", false);
    return o;
}

#if CONFIG_BRIDGE_ENABLE_IDEALLED
static cJSON *rgb_status_json(void)
{
    idealled_state_t led;
    idealled_ble_get_state(&led);
    cJSON *o = cJSON_CreateObject();
    cJSON_AddNumberToObject(o, "id", SHELLY_RGB_ID);
    cJSON_AddStringToObject(o, "source", "init");
    cJSON_AddBoolToObject(o, "output", led.power_on);
    cJSON_AddNumberToObject(o, "brightness", led.brightness_pct);
    cJSON *rgb = cJSON_CreateArray();
    cJSON_AddItemToArray(rgb, cJSON_CreateNumber(led.r));
    cJSON_AddItemToArray(rgb, cJSON_CreateNumber(led.g));
    cJSON_AddItemToArray(rgb, cJSON_CreateNumber(led.b));
    cJSON_AddItemToObject(o, "rgb", rgb);
    return o;
}

static cJSON *rgb_config_json(void)
{
    cJSON *o = cJSON_CreateObject();
    cJSON_AddNumberToObject(o, "id", SHELLY_RGB_ID);
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    cJSON_AddStringToObject(o, "name", s_rgb_name);
    xSemaphoreGive(s_mtx);
    cJSON_AddStringToObject(o, "in_mode", "dim");
    cJSON_AddStringToObject(o, "initial_state", "off");
    cJSON_AddBoolToObject(o, "auto_on", false);
    cJSON_AddBoolToObject(o, "auto_off", false);
    return o;
}
#endif

static cJSON *temp_status_json(int id, const truma_state_t *st)
{
    cJSON *o = cJSON_CreateObject();
    cJSON_AddNumberToObject(o, "id", id);
    bool valid = (id == 100) ? st->room_temp_valid : st->water_temp_valid;
    float tc   = (id == 100) ? st->current_temp_room_c : st->current_temp_water_c;
    if (valid && st->lin_alive) {
        double tc_r = round((double)tc * 10.0) / 10.0;
        double tf_r = round(((double)tc * 9.0 / 5.0 + 32.0) * 10.0) / 10.0;
        cJSON_AddNumberToObject(o, "tC", tc_r);
        cJSON_AddNumberToObject(o, "tF", tf_r);
        /* NotifyStatus is merged by the Cerbo. Explicitly clear the read error
         * reported before the first heater status arrived. */
        cJSON_AddNullToObject(o, "errors");
    } else {
        cJSON_AddNullToObject(o, "tC");
        cJSON_AddNullToObject(o, "tF");
        cJSON *errs = cJSON_CreateArray();
        cJSON_AddItemToArray(errs, cJSON_CreateString("read"));
        cJSON_AddItemToObject(o, "errors", errs);
    }
    return o;
}

static cJSON *temp_config_json(int id)
{
    int idx = (id == 100) ? 0 : 1;
    cJSON *o = cJSON_CreateObject();
    cJSON_AddNumberToObject(o, "id", id);
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    cJSON_AddStringToObject(o, "name", s_temp_names[idx]);
    xSemaphoreGive(s_mtx);
    cJSON_AddNumberToObject(o, "report_thr_C", 0.5);
    cJSON_AddNumberToObject(o, "offset_C", 0.0);
    return o;
}

static cJSON *sys_status_json(void)
{
    cJSON *o = cJSON_CreateObject();
    cJSON_AddStringToObject(o, "mac", s_mac_hex);
    cJSON_AddBoolToObject(o, "restart_required", false);
    cJSON_AddNumberToObject(o, "uptime", (double)(esp_timer_get_time() / 1000000LL));
    cJSON_AddNumberToObject(o, "cfg_rev", 1);
    return o;
}

static cJSON *sys_config_json(void)
{
    cJSON *o = cJSON_CreateObject();
    cJSON *dev = cJSON_CreateObject();
    cJSON_AddStringToObject(dev, "name", "Truma Combi Bridge");
    cJSON_AddStringToObject(dev, "mac", s_mac_hex);
    cJSON_AddStringToObject(dev, "fw_id", SHELLY_FW_ID);
    cJSON_AddItemToObject(o, "device", dev);
    return o;
}

static cJSON *full_status_json(const truma_state_t *st)
{
    cJSON *o = cJSON_CreateObject();
    cJSON_AddItemToObject(o, "sys", sys_status_json());
    for (int i = 0; i < SHELLY_SWITCH_SCAN_MAX; i++) {
        if (!switch_id_valid(i)) continue;
        char key[16];
        snprintf(key, sizeof(key), "switch:%d", i);
        cJSON_AddItemToObject(o, key, switch_status_json(i, st));
    }
    cJSON_AddItemToObject(o, "light:" SHELLY_LIGHT_KEY, light_status_json(st));
#if CONFIG_BRIDGE_ENABLE_IDEALLED
    cJSON_AddItemToObject(o, "rgb:7", rgb_status_json());
#endif
    cJSON_AddItemToObject(o, "temperature:100", temp_status_json(100, st));
    cJSON_AddItemToObject(o, "temperature:101", temp_status_json(101, st));
    return o;
}

static cJSON *full_config_json(void)
{
    cJSON *o = cJSON_CreateObject();
    cJSON_AddItemToObject(o, "sys", sys_config_json());
    for (int i = 0; i < SHELLY_SWITCH_SCAN_MAX; i++) {
        if (!switch_id_valid(i)) continue;
        char key[16];
        snprintf(key, sizeof(key), "switch:%d", i);
        cJSON_AddItemToObject(o, key, switch_config_json(i));
    }
    cJSON_AddItemToObject(o, "light:" SHELLY_LIGHT_KEY, light_config_json());
#if CONFIG_BRIDGE_ENABLE_IDEALLED
    cJSON_AddItemToObject(o, "rgb:7", rgb_config_json());
#endif
    cJSON_AddItemToObject(o, "temperature:100", temp_config_json(100));
    cJSON_AddItemToObject(o, "temperature:101", temp_config_json(101));
    return o;
}

static cJSON *components_json(const cJSON *params, const truma_state_t *st)
{
    int offset = 0;
    bool inc_cfg = false, inc_status = false;
    if (params) {
        const cJSON *off = cJSON_GetObjectItemCaseSensitive(params, "offset");
        if (cJSON_IsNumber(off) && off->valueint > 0) offset = off->valueint;
        const cJSON *inc = cJSON_GetObjectItemCaseSensitive(params, "include");
        if (cJSON_IsArray(inc)) {
            const cJSON *it = NULL;
            cJSON_ArrayForEach(it, inc) {
                if (cJSON_IsString(it)) {
                    if (!strcasecmp(it->valuestring, "config")) inc_cfg = true;
                    if (!strcasecmp(it->valuestring, "status")) inc_status = true;
                }
            }
        }
    }

    /* Use the same component list as Shelly.GetStatus and Shelly.GetConfig. */
    cJSON *status = full_status_json(st);
    cJSON *config = inc_cfg ? full_config_json() : NULL;
    cJSON *arr = cJSON_CreateArray();
    int total = 0;
    const cJSON *item = NULL;
    cJSON_ArrayForEach(item, status) {
        if (!strcmp(item->string, "sys")) continue;
        if (total >= offset && total - offset < SHELLY_COMPONENTS_PAGE) {
            cJSON *c = cJSON_CreateObject();
            cJSON_AddStringToObject(c, "key", item->string);
            if (inc_cfg) {
                cJSON *cfg = cJSON_DetachItemFromObjectCaseSensitive(config, item->string);
                if (cfg) cJSON_AddItemToObject(c, "config", cfg);
            }
            if (inc_status) cJSON_AddItemToObject(c, "status", cJSON_Duplicate(item, true));
            cJSON_AddItemToArray(arr, c);
        }
        total++;
    }
    cJSON_Delete(status);
    cJSON_Delete(config);

    cJSON *r = cJSON_CreateObject();
    cJSON_AddItemToObject(r, "components", arr);
    cJSON_AddNumberToObject(r, "cfg_rev", 1);
    cJSON_AddNumberToObject(r, "offset", offset);
    cJSON_AddNumberToObject(r, "total", total);
    return r;
}

/* ---------------------------------------------------------------- actions */


/* Switching a water mode on selects it. Switching off turns water off only
 * when that mode is the active one; turning off an inactive mode does nothing. */
static void set_water_switch(bool on, truma_water_mode_t mode)
{
    if (on) {
        truma_lin_set_water_mode(mode);
        return;
    }
    uint8_t current = TRUMA_WATER_OFF;
    if (!truma_lin_effective_water(&current)) return;
    if (current == (uint8_t)mode) truma_lin_set_water_mode(TRUMA_WATER_OFF);
}

static void apply_switch_set(int id, bool on)
{
    truma_state_t st;
    truma_lin_get_state(&st);
    app_config_t cfg;
    app_config_get(&cfg);

    switch (id) {
        case 0: {
            uint8_t fan = (st.heating_mode == TRUMA_FAN_HIGH) ? TRUMA_FAN_HIGH : TRUMA_FAN_ECO;
            truma_lin_set_room_heat(on, cfg.last_room_target_c, fan);
            break;
        }
        case 1:
            set_water_switch(on, TRUMA_WATER_ECO);
            break;
        case 2:
            set_water_switch(on, TRUMA_WATER_HOT);
            break;
        case 3:
            truma_lin_set_fan_mode(on ? TRUMA_FAN_HIGH : TRUMA_FAN_ECO);
            break;
        case 4:
            /* Energy options are mutually exclusive; turning the active one off keeps it. */
            if (on) truma_lin_set_energy(TRUMA_MIX_GAS, 0);
            break;
#if CONFIG_BRIDGE_ENABLE_IDEALLED
        case 5:
            idealled_ble_set_christmas_mode(on);
            break;
        case 6:
            /* Power: on resumes the last mode (Christmas or solid). */
            idealled_ble_set_power(on);
            break;
        case SW_BOOST:
            set_water_switch(on, TRUMA_WATER_BOOST);
            break;
        case SW_MIX1: if (on) truma_lin_set_energy(TRUMA_MIX_MIX, 900); break;
        case SW_MIX2: if (on) truma_lin_set_energy(TRUMA_MIX_MIX, 1800); break;
        case SW_EL1:  if (on) truma_lin_set_energy(TRUMA_MIX_ELECTRICITY, 900); break;
        case SW_EL2:  if (on) truma_lin_set_energy(TRUMA_MIX_ELECTRICITY, 1800); break;
        case SW_VENT: {
            uint8_t fan = (st.heating_mode == TRUMA_FAN_HIGH) ? TRUMA_FAN_HIGH : TRUMA_FAN_ECO;
            truma_lin_set_vent(on, fan);
            break;
        }
        /* SW_ERROR .. SW_ON_ELEC are read-only indicators. */
#endif
        default:
            break;
    }
}

static void apply_light_set(bool has_on, bool on, bool has_br, int brightness)
{
    truma_state_t st;
    truma_lin_get_state(&st);
    app_config_t cfg;
    app_config_get(&cfg);

    uint8_t target_c = has_br ? brightness_to_temp(brightness) : cfg.last_room_target_c;
    if (has_br && brightness > 0) {
        app_config_set_last_room_target(target_c);
    }

    uint8_t fan = (st.heating_mode == TRUMA_FAN_HIGH) ? TRUMA_FAN_HIGH : TRUMA_FAN_ECO;

    /* The Cerbo dimmer sends on = (brightness > 0), and its lowest slider value maps to
     * 5 C, so the slider can never mean "off". Turning the setpoint output off is a
     * true off (room target 0, fan off). */
    if (has_on && !on) {
        truma_lin_set_room_heat(false, 0, fan);
        return;
    }

    /* A positive setpoint turns room heat on, including after the slider was
     * set to 0 (which turns heat off). Brightness 0 is the off command above.
     * Do not end fan-only venting from the setpoint slider. */
    if (st.target_temp_room_c < 5) {
        if (st.heating_mode != TRUMA_FAN_OFF) {
            return;
        }
        if (!(has_on && on) && !(has_br && brightness > 0)) {
            return;
        }
    }

    truma_lin_set_room_heat(true, target_c < 5 ? 5 : target_c, fan);
}

/* ---------------------------------------------------------------- RPC dispatch */

static cJSON *rpc_result(const cJSON *id, cJSON *result)
{
    cJSON *r = cJSON_CreateObject();
    if (id) cJSON_AddItemToObject(r, "id", cJSON_Duplicate(id, true));
    cJSON_AddStringToObject(r, "src", s_dev_id);
    cJSON_AddItemToObject(r, "result", result ? result : cJSON_CreateObject());
    return r;
}

static cJSON *rpc_error(const cJSON *id, int code, const char *msg)
{
    cJSON *r = cJSON_CreateObject();
    if (id) cJSON_AddItemToObject(r, "id", cJSON_Duplicate(id, true));
    cJSON_AddStringToObject(r, "src", s_dev_id);
    cJSON *e = cJSON_CreateObject();
    cJSON_AddNumberToObject(e, "code", code);
    cJSON_AddStringToObject(e, "message", msg);
    cJSON_AddItemToObject(r, "error", e);
    return r;
}

static portMUX_TYPE s_diag_mux = portMUX_INITIALIZER_UNLOCKED;
static char s_diag_rpc[64];
static int64_t s_diag_rpc_ms = -1;
static uint32_t s_diag_rpc_count;
static char s_diag_lease[64];
static int64_t s_diag_lease_ms = -1;
typedef struct { char ip[48]; int64_t last_ms; } diag_client_t;
static diag_client_t s_diag_clients[4];

static void diag_client(httpd_req_t *req)
{
    struct sockaddr_storage ss;
    socklen_t len = sizeof(ss);
    char ip[48] = {0};
    if (getpeername(httpd_req_to_sockfd(req), (struct sockaddr *)&ss, &len) != 0) return;
    if (ss.ss_family == AF_INET) {
        inet_ntop(AF_INET, &((struct sockaddr_in *)&ss)->sin_addr, ip, sizeof(ip));
    }
#if LWIP_IPV6
    else if (ss.ss_family == AF_INET6) {
        struct sockaddr_in6 *a = (struct sockaddr_in6 *)&ss;
        if (IN6_IS_ADDR_V4MAPPED(&a->sin6_addr)) {
            inet_ntop(AF_INET, &a->sin6_addr.un.u32_addr[3], ip, sizeof(ip));
        } else {
            inet_ntop(AF_INET6, &a->sin6_addr, ip, sizeof(ip));
        }
    }
#endif
    if (!ip[0]) return;
    int64_t now = esp_timer_get_time() / 1000;
    portENTER_CRITICAL(&s_diag_mux);
    int slot = 0;
    for (int i = 0; i < 4; i++) {
        if (strcmp(s_diag_clients[i].ip, ip) == 0) { slot = i; break; }
        if (!s_diag_clients[i].ip[0]) { slot = i; break; }
        if (s_diag_clients[i].last_ms < s_diag_clients[slot].last_ms) slot = i;
    }
    strlcpy(s_diag_clients[slot].ip, ip, sizeof(s_diag_clients[slot].ip));
    s_diag_clients[slot].last_ms = now;
    portEXIT_CRITICAL(&s_diag_mux);
}

static cJSON *dispatch_rpc(const char *method, const cJSON *params, const cJSON *id)
{
    portENTER_CRITICAL(&s_diag_mux);
    strlcpy(s_diag_rpc, method, sizeof(s_diag_rpc));
    s_diag_rpc_ms = esp_timer_get_time() / 1000;
    s_diag_rpc_count++;
    portEXIT_CRITICAL(&s_diag_mux);
    truma_state_t st;
    truma_lin_get_state(&st);

    if (!strcasecmp(method, "Shelly.GetDeviceInfo")) return rpc_result(id, device_info_json(false));
    if (!strcasecmp(method, "Shelly.GetStatus"))     return rpc_result(id, full_status_json(&st));
    if (!strcasecmp(method, "Shelly.GetConfig"))     return rpc_result(id, full_config_json());
    if (!strcasecmp(method, "Shelly.GetComponents")) return rpc_result(id, components_json(params, &st));
    if (!strcasecmp(method, "Sys.GetStatus"))        return rpc_result(id, sys_status_json());
    if (!strcasecmp(method, "Sys.GetConfig"))        return rpc_result(id, sys_config_json());

    if (!strcasecmp(method, "Shelly.ListMethods")) {
        static const char *methods[] = {
            "Shelly.GetDeviceInfo", "Shelly.GetStatus", "Shelly.GetConfig",
            "Shelly.GetComponents", "Shelly.ListMethods",
            "Sys.GetStatus", "Sys.GetConfig",
            "Switch.GetStatus", "Switch.GetConfig", "Switch.SetConfig", "Switch.Set",
            "Light.GetStatus", "Light.GetConfig", "Light.SetConfig", "Light.Set",
#if CONFIG_BRIDGE_ENABLE_IDEALLED
            "RGB.GetStatus", "RGB.GetConfig", "RGB.SetConfig", "RGB.Set",
#endif
            "Temperature.GetStatus", "Temperature.GetConfig", "Temperature.SetConfig",
        };
        cJSON *res = cJSON_CreateObject();
        cJSON *arr = cJSON_CreateArray();
        for (size_t i = 0; i < sizeof(methods) / sizeof(methods[0]); i++) {
            cJSON_AddItemToArray(arr, cJSON_CreateString(methods[i]));
        }
        cJSON_AddItemToObject(res, "methods", arr);
        return rpc_result(id, res);
    }

    int cid = 0;
    if (params) {
        const cJSON *j_id = cJSON_GetObjectItemCaseSensitive(params, "id");
        if (cJSON_IsNumber(j_id)) cid = j_id->valueint;
    }

    if (!strcasecmp(method, "Switch.GetStatus")) {
        if (!switch_id_valid(cid)) return rpc_error(id, RPC_ERR_NOT_FOUND, "No such switch");
        return rpc_result(id, switch_status_json(cid, &st));
    }
    if (!strcasecmp(method, "Switch.GetConfig")) {
        if (!switch_id_valid(cid)) return rpc_error(id, RPC_ERR_NOT_FOUND, "No such switch");
        return rpc_result(id, switch_config_json(cid));
    }
    if (!strcasecmp(method, "Switch.SetConfig")) {
        if (!switch_id_valid(cid)) return rpc_error(id, RPC_ERR_NOT_FOUND, "No such switch");
        const cJSON *cfg = params ? cJSON_GetObjectItemCaseSensitive(params, "config") : NULL;
        const cJSON *nm = cfg ? cJSON_GetObjectItemCaseSensitive(cfg, "name") : NULL;
        if (cJSON_IsString(nm) && nm->valuestring[0]) {
            xSemaphoreTake(s_mtx, portMAX_DELAY);
            strlcpy(switch_name_slot(cid), nm->valuestring, SHELLY_NAME_LEN);
            xSemaphoreGive(s_mtx);
        }
        cJSON *res = cJSON_CreateObject();
        cJSON_AddBoolToObject(res, "restart_required", false);
        return rpc_result(id, res);
    }
    if (!strcasecmp(method, "Switch.Set")) {
        if (!switch_id_valid(cid)) return rpc_error(id, RPC_ERR_NOT_FOUND, "No such switch");
        const cJSON *j_on = params ? cJSON_GetObjectItemCaseSensitive(params, "on") : NULL;
        if (!cJSON_IsBool(j_on)) return rpc_error(id, RPC_ERR_BAD_ARGS, "Missing 'on'");
        bool was_on = switch_state_from_all(cid, &st);
        apply_switch_set(cid, cJSON_IsTrue(j_on));
        cJSON *res = cJSON_CreateObject();
        cJSON_AddBoolToObject(res, "was_on", was_on);
        return rpc_result(id, res);
    }

    if (!strcasecmp(method, "Light.GetStatus")) {
        if (cid != SHELLY_LIGHT_ID) return rpc_error(id, RPC_ERR_NOT_FOUND, "No such light");
        return rpc_result(id, light_status_json(&st));
    }
    if (!strcasecmp(method, "Light.GetConfig")) {
        if (cid != SHELLY_LIGHT_ID) return rpc_error(id, RPC_ERR_NOT_FOUND, "No such light");
        return rpc_result(id, light_config_json());
    }
    if (!strcasecmp(method, "Light.SetConfig")) {
        if (cid != SHELLY_LIGHT_ID) return rpc_error(id, RPC_ERR_NOT_FOUND, "No such light");
        const cJSON *cfg = params ? cJSON_GetObjectItemCaseSensitive(params, "config") : NULL;
        const cJSON *nm = cfg ? cJSON_GetObjectItemCaseSensitive(cfg, "name") : NULL;
        if (cJSON_IsString(nm) && nm->valuestring[0]) {
            xSemaphoreTake(s_mtx, portMAX_DELAY);
            strlcpy(s_light_name, nm->valuestring, SHELLY_NAME_LEN);
            xSemaphoreGive(s_mtx);
        }
        cJSON *res = cJSON_CreateObject();
        cJSON_AddBoolToObject(res, "restart_required", false);
        return rpc_result(id, res);
    }
    if (!strcasecmp(method, "Light.Set")) {
        if (cid != SHELLY_LIGHT_ID) return rpc_error(id, RPC_ERR_NOT_FOUND, "No such light");
        const cJSON *j_on = params ? cJSON_GetObjectItemCaseSensitive(params, "on") : NULL;
        const cJSON *j_br = params ? cJSON_GetObjectItemCaseSensitive(params, "brightness") : NULL;
        apply_light_set(cJSON_IsBool(j_on), cJSON_IsTrue(j_on),
                        cJSON_IsNumber(j_br), cJSON_IsNumber(j_br) ? j_br->valueint : 0);
        return rpc_result(id, cJSON_CreateObject());
    }

#if CONFIG_BRIDGE_ENABLE_IDEALLED
    if (!strcasecmp(method, "RGB.GetStatus")) {
        if (cid != SHELLY_RGB_ID) return rpc_error(id, RPC_ERR_NOT_FOUND, "No such RGB");
        return rpc_result(id, rgb_status_json());
    }
    if (!strcasecmp(method, "RGB.GetConfig")) {
        if (cid != SHELLY_RGB_ID) return rpc_error(id, RPC_ERR_NOT_FOUND, "No such RGB");
        return rpc_result(id, rgb_config_json());
    }
    if (!strcasecmp(method, "RGB.SetConfig")) {
        if (cid != SHELLY_RGB_ID) return rpc_error(id, RPC_ERR_NOT_FOUND, "No such RGB");
        const cJSON *cfg = params ? cJSON_GetObjectItemCaseSensitive(params, "config") : NULL;
        const cJSON *nm = cfg ? cJSON_GetObjectItemCaseSensitive(cfg, "name") : NULL;
        if (cJSON_IsString(nm) && nm->valuestring[0]) {
            xSemaphoreTake(s_mtx, portMAX_DELAY);
            strlcpy(s_rgb_name, nm->valuestring, SHELLY_NAME_LEN);
            xSemaphoreGive(s_mtx);
        }
        cJSON *res = cJSON_CreateObject();
        cJSON_AddBoolToObject(res, "restart_required", false);
        return rpc_result(id, res);
    }
    if (!strcasecmp(method, "RGB.Set")) {
        if (cid != SHELLY_RGB_ID) return rpc_error(id, RPC_ERR_NOT_FOUND, "No such RGB");
        idealled_state_t led;
        idealled_ble_get_state(&led);

        const cJSON *j_on  = params ? cJSON_GetObjectItemCaseSensitive(params, "on") : NULL;
        const cJSON *j_br  = params ? cJSON_GetObjectItemCaseSensitive(params, "brightness") : NULL;
        const cJSON *j_rgb = params ? cJSON_GetObjectItemCaseSensitive(params, "rgb") : NULL;

        if (cJSON_IsBool(j_on) && !cJSON_IsTrue(j_on)) {
            idealled_ble_set_power(false);
            return rpc_result(id, cJSON_CreateObject());
        }

        uint8_t br = cJSON_IsNumber(j_br) ? (uint8_t)j_br->valueint : led.brightness_pct;
        if (cJSON_IsArray(j_rgb) && cJSON_GetArraySize(j_rgb) == 3) {
            uint8_t r = (uint8_t)cJSON_GetArrayItem(j_rgb, 0)->valueint;
            uint8_t g = (uint8_t)cJSON_GetArrayItem(j_rgb, 1)->valueint;
            uint8_t b = (uint8_t)cJSON_GetArrayItem(j_rgb, 2)->valueint;
            idealled_ble_set_rgb(r, g, b, br);
        } else if (cJSON_IsNumber(j_br)) {
            if (led.christmas_mode) {
                idealled_ble_set_rgb(led.r, led.g, led.b, br);
            } else {
                idealled_ble_set_rgb(led.r, led.g, led.b, br);
            }
        } else if (cJSON_IsBool(j_on) && cJSON_IsTrue(j_on)) {
            idealled_ble_set_power(true);
        }
        return rpc_result(id, cJSON_CreateObject());
    }
#endif

    if (!strcasecmp(method, "Temperature.GetStatus")) {
        if (cid != 100 && cid != 101) return rpc_error(id, RPC_ERR_NOT_FOUND, "No such temperature");
        return rpc_result(id, temp_status_json(cid, &st));
    }
    if (!strcasecmp(method, "Temperature.GetConfig")) {
        if (cid != 100 && cid != 101) return rpc_error(id, RPC_ERR_NOT_FOUND, "No such temperature");
        return rpc_result(id, temp_config_json(cid));
    }
    if (!strcasecmp(method, "Temperature.SetConfig")) {
        if (cid != 100 && cid != 101) return rpc_error(id, RPC_ERR_NOT_FOUND, "No such temperature");
        const cJSON *cfg = params ? cJSON_GetObjectItemCaseSensitive(params, "config") : NULL;
        const cJSON *nm = cfg ? cJSON_GetObjectItemCaseSensitive(cfg, "name") : NULL;
        if (cJSON_IsString(nm) && nm->valuestring[0]) {
            xSemaphoreTake(s_mtx, portMAX_DELAY);
            strlcpy(s_temp_names[cid == 100 ? 0 : 1], nm->valuestring, SHELLY_NAME_LEN);
            xSemaphoreGive(s_mtx);
        }
        cJSON *res = cJSON_CreateObject();
        cJSON_AddBoolToObject(res, "restart_required", false);
        return rpc_result(id, res);
    }

    return rpc_error(id, RPC_ERR_NOT_FOUND, "Unknown method");
}

/* ---------------------------------------------------------------- WS push */

static void ws_add_fd(int fd)
{
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    for (int i = 0; i < s_ws_count; i++) {
        if (s_ws_fds[i] == fd) { xSemaphoreGive(s_mtx); return; }
    }
    if (s_ws_count < SHELLY_MAX_WS) {
        s_ws_fds[s_ws_count++] = fd;
    }
    xSemaphoreGive(s_mtx);
}

static void ws_remove_fd(int fd)
{
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    for (int i = 0; i < s_ws_count; i++) {
        if (s_ws_fds[i] == fd) {
            s_ws_fds[i] = s_ws_fds[--s_ws_count];
            break;
        }
    }
    xSemaphoreGive(s_mtx);
}

static void send_state_notification(const truma_state_t *st)
{
    if (!s_server || !st || !s_mtx) return;
    int fds[SHELLY_MAX_WS];
    int count = 0;
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    count = s_ws_count;
    memcpy(fds, s_ws_fds, sizeof(int) * count);
    xSemaphoreGive(s_mtx);
    if (count == 0) return;

    cJSON *msg = cJSON_CreateObject();
    cJSON_AddStringToObject(msg, "src", s_dev_id);
    cJSON_AddStringToObject(msg, "method", "NotifyStatus");
    cJSON *params = full_status_json(st);
    cJSON_AddNumberToObject(params, "ts", (double)(esp_timer_get_time() / 1000000.0));
    cJSON_AddItemToObject(msg, "params", params);

    char *payload = cJSON_PrintUnformatted(msg);
    cJSON_Delete(msg);
    if (!payload) return;

    httpd_ws_frame_t frame = {
        .type = HTTPD_WS_TYPE_TEXT,
        .payload = (uint8_t *)payload,
        .len = strlen(payload),
    };
    for (int i = 0; i < count; i++) {
        xSemaphoreTake(s_ws_send_mtx, portMAX_DELAY);
        esp_err_t err = httpd_ws_send_frame_async(s_server, fds[i], &frame);
        xSemaphoreGive(s_ws_send_mtx);
        if (err != ESP_OK) {
            ws_remove_fd(fds[i]);
            /* A partial frame makes the connection unusable. Let the client reconnect. */
            if (err != ESP_ERR_INVALID_ARG) httpd_sess_trigger_close(s_server, fds[i]);
        }
    }
    free(payload);
}

/* Network writes must never block the LIN task, which feeds the watchdog.
 * Notifications are coalesced; the worker always sends the latest state. */
static void notify_worker(void *arg)
{
    (void)arg;
    for (;;) {
        /* Send immediately on changes and periodically send a full status so
         * the Cerbo also recovers from any missed notification. */
        BaseType_t changed = xSemaphoreTake(s_notify_sem, pdMS_TO_TICKS(10000));
        truma_state_t st;
        truma_lin_get_state(&st);
        send_state_notification(&st);
        if (changed != pdTRUE) continue;
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}


bool shelly_rpc_is_enabled(void)
{
    return s_shelly_enabled;
}

void shelly_rpc_set_enabled(bool enabled)
{
    if (s_shelly_enabled == enabled) return;
    s_shelly_enabled = enabled;
    if (!enabled) {
        if (s_mdns_inited && s_mdns_shelly_added) {
            mdns_service_remove("_shelly", "_tcp");
            s_mdns_shelly_added = false;
        }
        if (s_server && s_mtx) {
            int fds[SHELLY_MAX_WS];
            int count = 0;
            xSemaphoreTake(s_mtx, portMAX_DELAY);
            count = s_ws_count;
            if (count > 0) memcpy(fds, s_ws_fds, sizeof(int) * (size_t)count);
            s_ws_count = 0;
            xSemaphoreGive(s_mtx);
            for (int i = 0; i < count; i++) {
                httpd_sess_trigger_close(s_server, fds[i]);
            }
        }
        event_log_add("RPC", "Shelly RPC + mDNS disabled (D-Bus mode)");
    } else {
        if (s_mdns_inited && !s_mdns_shelly_added) {
            mdns_txt_item_t txt[] = {
                { "gen", "2" },
                { "app", SHELLY_APP },
                { "ver", SHELLY_VER },
                { "id",  s_dev_id },
            };
            mdns_service_add(s_dev_id, "_shelly", "_tcp", 80, txt, sizeof(txt) / sizeof(txt[0]));
            s_mdns_shelly_added = true;
#if CONFIG_BRIDGE_NET_USB_NIC
            esp_netif_t *nif = net_mgr_get_netif();
            if (s_mdns_usb_ok && nif) mdns_netif_action(nif, MDNS_EVENT_ANNOUNCE_IP4);
#endif
        }
        event_log_add("RPC", "Shelly RPC + mDNS enabled (Shelly mode)");
    }
}

void shelly_rpc_notify_state(const truma_state_t *st)
{
    if (!s_shelly_enabled) return;
    if (st && s_notify_sem) xSemaphoreGive(s_notify_sem);
}

void shelly_rpc_notify_all(void)
{
    if (!s_shelly_enabled) return;
    truma_state_t st;
    truma_lin_get_state(&st);
    shelly_rpc_notify_state(&st);
}


bool shelly_rpc_peer_allowed(httpd_req_t *req)
{
#if CONFIG_BRIDGE_NET_USB_NIC
    struct sockaddr_storage ss;
    socklen_t len = sizeof(ss);
    if (getpeername(httpd_req_to_sockfd(req), (struct sockaddr *)&ss, &len) != 0) return false;
    uint32_t addr = 0;
    if (ss.ss_family == AF_INET) {
        addr = ntohl(((struct sockaddr_in *)&ss)->sin_addr.s_addr);
    } else if (ss.ss_family == AF_INET6) {
        const uint8_t *b = ((struct sockaddr_in6 *)&ss)->sin6_addr.s6_addr;
        /* IPv4-mapped IPv6 */
        if (b[10] == 0xff && b[11] == 0xff) {
            addr = ((uint32_t)b[12] << 24) | ((uint32_t)b[13] << 16) | ((uint32_t)b[14] << 8) | b[15];
        } else {
            return false;
        }
    } else {
        return false;
    }
    return (addr & 0xFFFFFF00u) == 0xAC1A1A00u; /* 172.26.26.0/24 */
#else
    (void)req;
    return true;
#endif
}

static bool rpc_method_is_write(const char *method)
{
    if (!method) return false;
    size_t n = strlen(method);
    if (n >= 4 && strcasecmp(method + n - 4, ".Set") == 0) return true;
    if (n >= 10 && strcasecmp(method + n - 10, ".SetConfig") == 0) return true;
    if (strcasecmp(method, "Shelly.Reboot") == 0) return true;
    if (strcasecmp(method, "Shelly.Update") == 0) return true;
    return false;
}

/* ---------------------------------------------------------------- HTTP/WS handlers */

static esp_err_t send_json(httpd_req_t *req, cJSON *obj)
{
    char *s = cJSON_PrintUnformatted(obj);
    cJSON_Delete(obj);
    if (!s) return httpd_resp_send_500(req);
    httpd_resp_set_type(req, "application/json");
    esp_err_t err = httpd_resp_sendstr(req, s);
    free(s);
    return err;
}

static esp_err_t handle_http_shelly(httpd_req_t *req)
{
    if (!s_shelly_enabled) return httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "Shelly RPC disabled in D-Bus mode");
    return send_json(req, device_info_json(true));
}

static esp_err_t handle_rpc_post(httpd_req_t *req)
{
    if (!s_shelly_enabled) return httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "Shelly RPC disabled in D-Bus mode");
    diag_client(req);
    int len = req->content_len;
    if (len <= 0 || len > 2048) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Bad length");
    char *buf = malloc((size_t)len + 1);
    if (!buf) return httpd_resp_send_500(req);
    int got = httpd_req_recv(req, buf, (size_t)len);
    if (got <= 0) { free(buf); return ESP_FAIL; }
    buf[got] = '\0';

    cJSON *root = cJSON_Parse(buf);
    free(buf);
    if (!root) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");

    const cJSON *m = cJSON_GetObjectItemCaseSensitive(root, "method");
    const cJSON *p = cJSON_GetObjectItemCaseSensitive(root, "params");
    const cJSON *id = cJSON_GetObjectItemCaseSensitive(root, "id");
    if (cJSON_IsString(m) && rpc_method_is_write(m->valuestring) && !shelly_rpc_peer_allowed(req)) {
        cJSON_Delete(root);
        return httpd_resp_send_err(req, HTTPD_403_FORBIDDEN, "Control is limited to the Cerbo subnet");
    }
    cJSON *resp = (cJSON_IsString(m)) ? dispatch_rpc(m->valuestring, p, id)
                                      : rpc_error(id, RPC_ERR_BAD_REQ, "Missing method");
    cJSON_Delete(root);
    return send_json(req, resp);
}

static esp_err_t handle_rpc_ws(httpd_req_t *req)
{
    if (!s_shelly_enabled) return httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "Shelly RPC disabled in D-Bus mode");
    diag_client(req);
    if (req->method == HTTP_GET) {
        struct timeval tv = { .tv_sec = 1, .tv_usec = 0 };
        setsockopt(httpd_req_to_sockfd(req), SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
        ws_add_fd(httpd_req_to_sockfd(req));
        if (s_notify_sem) xSemaphoreGive(s_notify_sem);
        ESP_LOGI(TAG, "Shelly WS client connected (fd=%d)", httpd_req_to_sockfd(req));
        return ESP_OK;
    }

    httpd_ws_frame_t pkt = { .type = HTTPD_WS_TYPE_TEXT };
    if (httpd_ws_recv_frame(req, &pkt, 0) != ESP_OK) return ESP_FAIL;
    if (pkt.type == HTTPD_WS_TYPE_CLOSE) {
        ws_remove_fd(httpd_req_to_sockfd(req));
        return ESP_OK;
    }
    if (pkt.len == 0 || pkt.len > 2048) return ESP_OK;

    uint8_t *buf = malloc(pkt.len + 1);
    if (!buf) return ESP_ERR_NO_MEM;
    pkt.payload = buf;
    esp_err_t err = httpd_ws_recv_frame(req, &pkt, pkt.len);
    if (err != ESP_OK) { free(buf); return err; }
    buf[pkt.len] = '\0';

    cJSON *root = cJSON_Parse((char *)buf);
    free(buf);
    if (!root) return ESP_OK;

    const cJSON *m = cJSON_GetObjectItemCaseSensitive(root, "method");
    const cJSON *p = cJSON_GetObjectItemCaseSensitive(root, "params");
    const cJSON *id = cJSON_GetObjectItemCaseSensitive(root, "id");
    if (cJSON_IsString(m) && rpc_method_is_write(m->valuestring) && !shelly_rpc_peer_allowed(req)) {
        cJSON_Delete(root);
        return ESP_OK;
    }
    if (cJSON_IsString(m) && id) {
        cJSON *resp = dispatch_rpc(m->valuestring, p, id);
        char *out = cJSON_PrintUnformatted(resp);
        cJSON_Delete(resp);
        if (out) {
            httpd_ws_frame_t tx = {
                .type = HTTPD_WS_TYPE_TEXT,
                .payload = (uint8_t *)out,
                .len = strlen(out),
            };
            xSemaphoreTake(s_ws_send_mtx, portMAX_DELAY);
            httpd_ws_send_frame(req, &tx);
            xSemaphoreGive(s_ws_send_mtx);
            free(out);
        }
    }
    cJSON_Delete(root);
    return ESP_OK;
}

static esp_err_t handle_rpc_get_method(httpd_req_t *req)
{
    if (!s_shelly_enabled) return httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "Shelly RPC disabled in D-Bus mode");
    diag_client(req);
    const char *method = req->uri + 5;
    char mname[64];
    const char *q = strchr(method, '?');
    size_t mlen = q ? (size_t)(q - method) : strlen(method);
    if (mlen == 0 || mlen >= sizeof(mname)) return httpd_resp_send_404(req);
    memcpy(mname, method, mlen);
    mname[mlen] = '\0';

    cJSON *params = cJSON_CreateObject();
    char qbuf[256];
    if (httpd_req_get_url_query_str(req, qbuf, sizeof(qbuf)) == ESP_OK) {
        char val[32];
        if (httpd_query_key_value(qbuf, "id", val, sizeof(val)) == ESP_OK) {
            cJSON_AddNumberToObject(params, "id", atoi(val));
        }
        if (httpd_query_key_value(qbuf, "offset", val, sizeof(val)) == ESP_OK) {
            cJSON_AddNumberToObject(params, "offset", atoi(val));
        }
        {
            char inc[96];
            if (httpd_query_key_value(qbuf, "include", inc, sizeof(inc)) == ESP_OK) {
                cJSON *list = cJSON_AddArrayToObject(params, "include");
                if (strstr(inc, "config")) cJSON_AddItemToArray(list, cJSON_CreateString("config"));
                if (strstr(inc, "status")) cJSON_AddItemToArray(list, cJSON_CreateString("status"));
            }
        }
        if (httpd_query_key_value(qbuf, "on", val, sizeof(val)) == ESP_OK) {
            cJSON_AddBoolToObject(params, "on", !strcasecmp(val, "true") || !strcmp(val, "1"));
        }
        if (httpd_query_key_value(qbuf, "brightness", val, sizeof(val)) == ESP_OK) {
            cJSON_AddNumberToObject(params, "brightness", atoi(val));
        }
    }

    cJSON *id = cJSON_CreateNumber(1);
    if (rpc_method_is_write(mname) && !shelly_rpc_peer_allowed(req)) {
        cJSON_Delete(params);
        return httpd_resp_send_err(req, HTTPD_403_FORBIDDEN, "Control is limited to the Cerbo subnet");
    }
    cJSON *resp = dispatch_rpc(mname, params, id);
    cJSON_Delete(params);
    cJSON_Delete(id);

    cJSON *res = cJSON_DetachItemFromObjectCaseSensitive(resp, "result");
    if (res) {
        cJSON_Delete(resp);
        return send_json(req, res);
    }
    return send_json(req, resp);
}

/* ---------------------------------------------------------------- mDNS & init */

#if CONFIG_BRIDGE_NET_USB_NIC


/* Runs in the default event loop; mdns_netif_action only queues the request. */
static void shelly_lease_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg; (void)base; (void)id;
    esp_netif_t *nif = net_mgr_get_netif();
    const ip_event_ap_staipassigned_t *evt = (const ip_event_ap_staipassigned_t *)data;
    if (evt && nif && evt->esp_netif == nif) {
        char lease[64];
        snprintf(lease, sizeof(lease), IPSTR " (%02X:%02X:%02X:%02X:%02X:%02X)",
                 IP2STR(&evt->ip), evt->mac[0], evt->mac[1], evt->mac[2],
                 evt->mac[3], evt->mac[4], evt->mac[5]);
        portENTER_CRITICAL(&s_diag_mux);
        strlcpy(s_diag_lease, lease, sizeof(s_diag_lease));
        s_diag_lease_ms = esp_timer_get_time() / 1000;
        portEXIT_CRITICAL(&s_diag_mux);
    }
    if (!s_shelly_enabled || !s_mdns_usb_ok || !nif || (evt && evt->esp_netif != nif)) return;
    esp_err_t e = mdns_netif_action(nif, MDNS_EVENT_ANNOUNCE_IP4);
    event_log_add("MDNS", "mDNS re-announce after USB NIC lease: %s", esp_err_to_name(e));
}
#endif

static void start_mdns(void)
{
    if (mdns_init() != ESP_OK) {
        ESP_LOGW(TAG, "mdns_init failed");
        return;
    }
    mdns_hostname_set(s_dev_id);
    mdns_instance_name_set("Truma Combi Bridge");

    mdns_txt_item_t txt[] = {
        { "gen", "2" },
        { "app", SHELLY_APP },
        { "ver", SHELLY_VER },
        { "id",  s_dev_id },
    };
    s_mdns_inited = true;
    if (s_shelly_enabled) {
        mdns_service_add(s_dev_id, "_shelly", "_tcp", 80, txt, sizeof(txt) / sizeof(txt[0]));
        s_mdns_shelly_added = true;
    }
    mdns_service_add("Truma Combi Bridge", "_http", "_tcp", 80, NULL, 0);

    esp_netif_t *nif = net_mgr_get_netif();
    if (nif) {
        esp_err_t re = mdns_register_netif(nif);
#if CONFIG_BRIDGE_NET_USB_NIC
        /* Registering a custom netif does not enable mDNS on it. */
        if (re == ESP_OK) {
            re = mdns_netif_action(nif, MDNS_EVENT_ENABLE_IP4);
            if (re == ESP_OK) s_mdns_usb_ok = true;
        }
#endif
        if (re != ESP_OK) {
            ESP_LOGW(TAG, "mDNS setup on network interface failed: %s", esp_err_to_name(re));
        }
    }
    event_log_add("MDNS", "Advertising %s._shelly._tcp (gen=2, app=%s)", s_dev_id, SHELLY_APP);
}

esp_err_t shelly_rpc_init(httpd_handle_t server)
{
    s_server = server;
    s_mtx = xSemaphoreCreateMutex();
    s_ws_send_mtx = xSemaphoreCreateMutex();
    if (!s_mtx || !s_ws_send_mtx) return ESP_ERR_NO_MEM;
    SemaphoreHandle_t notify = xSemaphoreCreateBinary();
    if (!notify) return ESP_ERR_NO_MEM;
    s_notify_sem = notify;
    if (xTaskCreate(notify_worker, "shelly_notify", 4096, NULL, 4, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }

    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    snprintf(s_mac_hex, sizeof(s_mac_hex), "%02X%02X%02X%02X%02X%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    snprintf(s_mac_lower, sizeof(s_mac_lower), "%02x%02x%02x%02x%02x%02x",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    snprintf(s_dev_id, sizeof(s_dev_id), "shellypro4pm-%s", s_mac_lower);

    static const httpd_uri_t uri_shelly = {
        .uri = "/shelly", .method = HTTP_GET, .handler = handle_http_shelly,
    };
    static const httpd_uri_t uri_rpc_ws = {
        .uri = "/rpc", .method = HTTP_GET, .handler = handle_rpc_ws, .is_websocket = true,
    };
    static const httpd_uri_t uri_rpc_post = {
        .uri = "/rpc", .method = HTTP_POST, .handler = handle_rpc_post,
    };
    static const httpd_uri_t uri_rpc_get = {
        .uri = "/rpc/*", .method = HTTP_GET, .handler = handle_rpc_get_method,
    };

    httpd_register_uri_handler(server, &uri_shelly);
    httpd_register_uri_handler(server, &uri_rpc_ws);
    httpd_register_uri_handler(server, &uri_rpc_post);
    httpd_register_uri_handler(server, &uri_rpc_get);

    s_shelly_enabled = !app_config_is_dbus_mode();
    start_mdns();
#if CONFIG_BRIDGE_NET_USB_NIC
    /* The boot-time announce can go out before the GX has opened the USB link, so
     * re-announce whenever our DHCP server leases the GX an address (boot, replug,
     * GX reboot). If the lease came first, the initial enable already announced. */
    esp_err_t lease_err = esp_event_handler_register(IP_EVENT, IP_EVENT_AP_STAIPASSIGNED,
                                                     &shelly_lease_event_handler, NULL);
    if (lease_err != ESP_OK) {
        ESP_LOGW(TAG, "mDNS lease handler registration failed: %s", esp_err_to_name(lease_err));
    }
#endif
#if CONFIG_BRIDGE_ENABLE_IDEALLED
    event_log_add("RPC", "Shelly Gen2+ RPC ready (%s: switch:0..6, light:8, rgb:7, switch:9..20, temp:100..101)", s_dev_id);
#else
    event_log_add("RPC", "Shelly Gen2+ RPC ready (%s: switch:0..4, light:0, temp:100..101)", s_dev_id);
#endif
    return ESP_OK;
}

const char *shelly_rpc_device_id(void)
{
    return s_dev_id;
}

cJSON *shelly_rpc_diagnostics(void)
{
    cJSON *o = cJSON_CreateObject();
    char method[64] = "", transport[64] = "", ip[32] = "";
    diag_client_t clients[4];
    char lease[64];
    int64_t rpc_ms, lease_ms, now = esp_timer_get_time() / 1000;
    uint32_t count;
    portENTER_CRITICAL(&s_diag_mux);
    memcpy(method, s_diag_rpc, sizeof(method));
    memcpy(lease, s_diag_lease, sizeof(lease));
    memcpy(clients, s_diag_clients, sizeof(clients));
    rpc_ms = s_diag_rpc_ms;
    lease_ms = s_diag_lease_ms;
    count = s_diag_rpc_count;
    portEXIT_CRITICAL(&s_diag_mux);

    net_mgr_get_transport_desc(transport, sizeof(transport));
    net_mgr_get_ip(ip, sizeof(ip));
    cJSON_AddStringToObject(o, "link", transport);
    cJSON_AddStringToObject(o, "bridge_ip", ip);
#if CONFIG_BRIDGE_NET_USB_NIC
    cJSON_AddStringToObject(o, "cerbo_lease", lease_ms >= 0 ? lease : "no lease event since boot (configured 172.26.26.2)");
    diagnostics_add_age(o, "lease_age_s", lease_ms < 0 ? -1 : now - lease_ms);
#else
    cJSON_AddStringToObject(o, "cerbo_lease", "WiFi transport");
#endif
    cJSON *arr = cJSON_AddArrayToObject(o, "shelly_clients");
    for (int i = 0; i < 4; i++) {
        if (clients[i].ip[0]) {
            char t[96];
            snprintf(t, sizeof(t), "%s (last seen %.1f s ago)", clients[i].ip,
                     (double)(now - clients[i].last_ms) / 1000.0);
            cJSON_AddItemToArray(arr, cJSON_CreateString(t));
        }
    }
    int ws = 0;
    if (s_mtx && xSemaphoreTake(s_mtx, portMAX_DELAY) == pdTRUE) {
        ws = s_ws_count;
        xSemaphoreGive(s_mtx);
    }
    cJSON_AddNumberToObject(o, "websocket_connections", ws);
    cJSON_AddStringToObject(o, "last_rpc", rpc_ms >= 0 ? method : "none");
    diagnostics_add_age(o, "last_rpc_age_s", rpc_ms < 0 ? -1 : now - rpc_ms);
    cJSON_AddNumberToObject(o, "rpc_count", count);
    return o;
}
