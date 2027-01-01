#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

typedef struct {
    bool connected;
    bool ready;              /* true once GATT discovered & 3 s settle elapsed */
    bool is_type1;           /* false = TYPE2 (TURN/SGLS/DOOD), true = TYPE1 (LEDON/COLO/DATS) */
    uint16_t led_count;      /* default 100 for TYPE2 */
    char dev_name[32];
    char dev_mac[18];        /* AA:BB:CC:DD:EE:FF */
    int8_t rssi;

    /* Logical light state */
    bool power_on;
    uint8_t r;
    uint8_t g;
    uint8_t b;
    uint8_t brightness_pct;  /* 1..100 */
    bool christmas_mode;
} idealled_state_t;

typedef void (*idealled_state_cb_t)(const idealled_state_t *state);

esp_err_t idealled_ble_start(idealled_state_cb_t on_change);
void idealled_ble_get_state(idealled_state_t *out);
bool idealled_ble_read_rssi(int8_t *rssi);

esp_err_t idealled_ble_set_power(bool on);
esp_err_t idealled_ble_set_rgb(uint8_t r, uint8_t g, uint8_t b, uint8_t brightness_pct);
esp_err_t idealled_ble_set_christmas_mode(bool on);
void idealled_ble_reconnect(void);

/* Save a changed fairy light state; force skips the debounce (before reboot). */
esp_err_t idealled_ble_save(bool force);
