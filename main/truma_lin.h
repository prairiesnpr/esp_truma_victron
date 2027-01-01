#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

typedef enum {
    TRUMA_WATER_OFF   = 0,
    TRUMA_WATER_ECO   = 40,
    TRUMA_WATER_HOT   = 60,
    TRUMA_WATER_BOOST = 200,
} truma_water_mode_t;

typedef enum {
    TRUMA_FAN_OFF  = 0,
    TRUMA_FAN_ECO  = 1,
    TRUMA_FAN_HIGH = 10,
} truma_fan_mode_t;

typedef enum {
    TRUMA_MIX_NONE        = 0,
    TRUMA_MIX_GAS         = 1,
    TRUMA_MIX_ELECTRICITY = 2,
    TRUMA_MIX_MIX         = 3,
} truma_energy_mix_t;

typedef struct {
    /* Link health */
    bool lin_alive;              /* true if valid LIN frames seen within last 10 s */
    bool cp_plus_registered;     /* true once CP Plus sent Assign NAD or PID 0x18 */
    bool has_status;             /* true once at least one 0x33 status frame parsed */
    bool has_clock;              /* true once at least one 0x15 clock frame parsed */
    uint32_t rx_frames;
    uint32_t tx_frames;
    uint32_t checksum_errors;
    int64_t last_rx_ms;

    /* Live readings */
    bool room_temp_valid;
    float current_temp_room_c;
    bool water_temp_valid;
    float current_temp_water_c;
    bool voltage_valid;
    float supply_voltage_v;

    /* Active targets & modes */
    uint8_t target_temp_room_c;  /* 0 = off, 5..30 C */
    uint8_t heating_mode;        /* truma_fan_mode_t */
    uint8_t target_temp_water_c; /* 0, 40, 60, 200 */
    uint8_t energy_mix;          /* truma_energy_mix_t */
    uint16_t el_power_level_w;   /* 0, 900, 1800 */

    /* Diagnostics */
    uint8_t operating_status;
    uint16_t error_code;

    /* CP Plus clock */
    uint8_t clock_hour;
    uint8_t clock_min;
    uint8_t clock_sec;
    uint8_t clock_mode;          /* 0 = 24h, 1 = 12h */
    uint8_t clock_source;        /* 1 = manual, 2 = inetbox */

    /* Pending outbound commands */
    bool heater_update_pending;
    bool clock_update_pending;
} truma_state_t;

typedef void (*truma_state_cb_t)(const truma_state_t *state);

enum {
    DEMO_SIM_NONE = 0,
    DEMO_SIM_WARNING = 1,
    DEMO_SIM_FAULT = 2,
    DEMO_SIM_FREEZE_RISK = 3,
    DEMO_SIM_FREEZING = 4,
    DEMO_SIM_LINK = 5,
    DEMO_SIM_ROOM = 6
};
esp_err_t truma_lin_set_demo_simulation(int mode);
int truma_lin_demo_simulation(void);
bool truma_lin_effective_room(uint8_t *temp);

esp_err_t truma_lin_start(truma_state_cb_t on_change);
void truma_lin_get_state(truma_state_t *out);

/* High-level control setters (thread-safe; queue a 0x32 upload to CP Plus) */
esp_err_t truma_lin_set_room_heat(bool on, uint8_t target_c, uint8_t fan_mode);
esp_err_t truma_lin_set_water_mode(truma_water_mode_t mode);
esp_err_t truma_lin_set_fan_mode(truma_fan_mode_t fan_mode);
/* Fan-only venting: room target off, fan running at fan_mode (Eco/High). */
esp_err_t truma_lin_set_vent(bool on, uint8_t fan_mode);
esp_err_t truma_lin_set_energy(truma_energy_mix_t mix, uint16_t el_power_w);

/* Queue a CP Plus clock write (0x14) with local HH:MM:SS */
esp_err_t truma_lin_set_clock(uint8_t hour, uint8_t minute, uint8_t second);

bool truma_lin_task_running(void);
bool truma_lin_effective_water(uint8_t *mode);
