#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

/* Target mode applied when Shelly "Truma Electric" switch (switch:4) is ON. */
typedef enum {
    ELEC_MODE_MIX1 = 0, /* Mix, 900 W */
    ELEC_MODE_MIX2 = 1, /* Mix, 1800 W (default) */
    ELEC_MODE_EL1  = 2, /* Electric only, 900 W */
    ELEC_MODE_EL2  = 3, /* Electric only, 1800 W */
} electric_target_mode_t;

typedef enum {
    GX_MODE_SHELLY = 0, /* Shelly RPC + mDNS (default, nothing installed on GX) */
    GX_MODE_DBUS   = 1, /* Native Venus OS D-Bus driver (Shelly RPC + mDNS disabled) */
} gx_mode_t;

typedef struct {
    uint8_t last_room_target_c;      /* 5..30 C, default 20 */
    bool temp_fahrenheit;            /* display unit, default false = Celsius */
    uint8_t electric_target_mode;    /* electric_target_mode_t, default ELEC_MODE_MIX2 */
    bool clock_12h;                  /* CP Plus clock format, default false = 24 h */
    bool clock_sync_enable;          /* sync CP Plus clock when ESP time is valid */
    uint8_t gx_mode;                 /* gx_mode_t, default GX_MODE_SHELLY */
    bool demo_mode;                  /* simulate live Truma without LIN, default false */
    float freeze_risk_c;             /* default 5 C */
    float freezing_c;                /* default 0 C */
    bool heater_diesel;              /* false = Combi / Combi E */
    uint16_t room_timeout_min;       /* default 60 minutes */
    float room_tolerance_c;          /* temperature difference, default 1 C */
    uint32_t notify_mask;            /* enabled notification bits */
    char tz_posix[64];               /* POSIX TZ string */
    char wifi_ssid[33];              /* WiFi STA SSID (used when BRIDGE_NET_WIFI) */
    char wifi_pass[65];              /* WiFi STA password */
    char idealled_target[32];        /* Optional BLE MAC or name filter (blank = auto) */
} app_config_t;

esp_err_t app_config_init(void);
void app_config_get(app_config_t *out);
esp_err_t app_config_save(const app_config_t *cfg);
esp_err_t app_config_set_last_room_target(uint8_t temp_c);
const char *app_config_elec_mode_name(uint8_t mode);
const char *app_config_gx_mode_name(uint8_t mode);
bool app_config_is_dbus_mode(void);
bool app_config_is_demo_mode(void);
bool app_config_is_heater_diesel(void);
