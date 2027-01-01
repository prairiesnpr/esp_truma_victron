/*
 * Plain ESP-IDF Truma CP Plus LIN 2.x Slave Driver (iNet Box emulator)
 *
 * Implements the Truma LIN/TIN-bus slave protocol (MIT-licensed specification
 * derived from inetbox.py / inetbox2mqtt):
 *   - Hardware UART1 at 9600 8N1 with UART_BREAK frame sync
 *   - LIN 2.x enhanced checksum for normal frames (PID 0x18, 0x20-0x22)
 *   - LIN 2.x classic checksum for diagnostic transport frames (PID 0x3C/0x3D)
 *   - CP Plus Init (PR SET) registration (0xB2 Read-by-ID, 0xB0 Assign NAD, 0xB9 Heartbeat)
 *   - Status download (0xBB -> 0x33 heater, 0x15 clock, 0x0D counter)
 *   - Command upload (0xBA -> 0x32 heater, 0x14 clock)
 */
#include "diagnostics.h"
#include "truma_lin.h"
#include "app_config.h"
#include "event_log.h"

#include <string.h>
#include <stdio.h>
#include <stdarg.h>
#include <time.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/queue.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_task_wdt.h"
#include "esp_log.h"
#include "sdkconfig.h"

static const char *TAG = "truma_lin";

#define LIN_UART_NUM        ((uart_port_t)CONFIG_TRUMA_LIN_UART_NUM)
#define LIN_BAUD_RATE       9600
#define LIN_PID_M2S         0x3C
#define LIN_PID_S2M         0x3D
#define LIN_PID_INET_POLL   0x18
#define LIN_NAD_DEFAULT     0x03
#define LIN_NAD_BROADCAST   0x7F

#define TX_QUEUE_CAP        16
#define REASM_MAX_LEN       64
#define LIN_ALIVE_TIMEOUT_MS 10000

static const uint8_t TRUMA_IDENTIFIER[4] = { 0x17, 0x46, 0x00, 0x1F };
static const uint8_t STATUS_PREAMBLE[10] = { 0x00, 0x1E, 0x00, 0x00, 0x22, 0xFF, 0xFF, 0xFF, 0x54, 0x01 };

/* Transport-layer 0x3D response ring buffer */
static uint8_t s_tx_frames[TX_QUEUE_CAP][8];
static bool s_tx_heater[TX_QUEUE_CAP];
static size_t s_tx_head;
static size_t s_tx_tail;
static size_t s_tx_count;

/* Multi-frame 0x3C reassembly */
static uint8_t s_reasm_sid;
static uint8_t s_reasm_buf[REASM_MAX_LEN];
static size_t s_reasm_len;
static size_t s_reasm_expected;
static bool s_reasm_active;

/* Protocol internal state (protected by s_mtx) */
static SemaphoreHandle_t s_mtx;
static truma_state_t s_state;
static truma_state_cb_t s_on_change;
static uint8_t s_nad = LIN_NAD_DEFAULT;
static uint8_t s_cmd_counter = 1;
static uint8_t s_raw_u3 = 0;

/* Preserved clock display bytes from CP Plus 0x15 */
static uint8_t s_clk_d3 = 0;
static uint8_t s_clk_d4 = 0;
static uint8_t s_clk_d5 = 0;

/* Desired outbound values */
static struct {
    bool pending;
    bool seeded;       /* wanted state copied from a real 0x33 */
    bool fetched;      /* CP Plus has been given the upload at least once */
    uint8_t retries;
    int64_t fetched_ms;
    uint8_t changed;   /* fields the user set before the first 0x33 */
    bool submitted;    /* at least one upload built for this pending update */
    uint8_t target_temp_room_c;
    uint8_t heating_mode;
    uint8_t target_temp_water_c;
    uint8_t energy_mix;
    uint16_t el_power_level_w;
} s_want_heater;

#define WANT_ROOM   0x01
#define WANT_FAN    0x02
#define WANT_WATER  0x04
#define WANT_ENERGY 0x08
#define WANT_POWER  0x10
#define HEATER_CONFIRM_TIMEOUT_MS 30000
#define HEATER_MAX_RETRIES 3
static uint16_t s_uploaded[5]; /* last upload: room, fan, water, energy, power */
static uint32_t s_status_count;
static char s_raw_33[64], s_raw_20[32];
static int64_t s_last_20 = -1;


static bool s_heater_frames_queued;
static uint8_t s_heater_frames_left;
static volatile bool s_lin_task_running;
static uint8_t s_echo_expect[9];
static size_t s_echo_len;
static size_t s_echo_pos;
static int64_t s_echo_until_ms;

static struct {
    bool pending;
    uint8_t hour;
    uint8_t minute;
    uint8_t second;
    uint8_t mode;
} s_want_clock;

#define DIAG_HISTORY 8
typedef struct {
    bool used;
    bool superseded;
    char command[64];
    int64_t queued_ms, fetched_ms, reflected_ms;
    uint8_t room, fan, water, energy;
    uint16_t power;
} diag_change_t;

static diag_change_t s_diag_changes[DIAG_HISTORY];
static unsigned s_diag_next;
static int64_t s_diag_last_status = -1, s_diag_last_fetch = -1;
static int64_t s_diag_clock_queued = -1, s_diag_clock_fetched = -1;
static char s_diag_clock_sent[32];
static bool s_diag_nad_assigned;
static uint32_t s_diag_quiet, s_diag_frame_err, s_diag_parity_err, s_diag_overflow;
static char s_diag_last_applied[64];
static int64_t s_diag_last_applied_ms = -1;
static struct { int64_t sec; uint32_t rx, tx; } s_diag_rate[6];

static int64_t diag_now(void) { return esp_timer_get_time() / 1000; }

static void diag_count_locked(bool tx)
{
    int64_t sec = diag_now() / 1000;
    unsigned i = (unsigned)(sec % 6);
    if (s_diag_rate[i].sec != sec) {
        s_diag_rate[i].sec = sec;
        s_diag_rate[i].rx = s_diag_rate[i].tx = 0;
    }
    if (tx) s_diag_rate[i].tx++; else s_diag_rate[i].rx++;
}

/* Only records commands; never queues a heater update. */
static void diag_record(const char *fmt, ...)
{
    char buf[64];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    for (int i = 0; i < DIAG_HISTORY; i++) {
        diag_change_t *c = &s_diag_changes[i];
        if (c->used && c->reflected_ms < 0) c->superseded = true;
    }
    diag_change_t *c = &s_diag_changes[s_diag_next % DIAG_HISTORY];
    s_diag_next++;
    memset(c, 0, sizeof(*c));
    c->used = true;
    strlcpy(c->command, buf, sizeof(c->command));
    c->queued_ms = diag_now();
    c->fetched_ms = c->reflected_ms = -1;
    xSemaphoreGive(s_mtx);
}

static QueueHandle_t s_uart_queue;

/* ---------------------------------------------------------------- helpers */

static uint8_t lin_checksum(const uint8_t *data, size_t len)
{
    uint16_t sum = 0;
    for (size_t i = 0; i < len; i++) {
        sum = (uint16_t)((sum + data[i]) % 0xFF);
    }
    uint8_t cs = (uint8_t)(~sum & 0xFF);
    if (cs == 0xFF) cs = 0x00;
    return cs;
}

static bool lin_check_pid_parity(uint8_t raw_pid, uint8_t *out_pid)
{
    uint8_t p0 = ((raw_pid >> 0) & 1) ^ ((raw_pid >> 1) & 1) ^ ((raw_pid >> 2) & 1) ^ ((raw_pid >> 4) & 1);
    uint8_t p1 = !(((raw_pid >> 1) & 1) ^ ((raw_pid >> 3) & 1) ^ ((raw_pid >> 4) & 1) ^ ((raw_pid >> 5) & 1));
    if (p0 != ((raw_pid >> 6) & 1) || p1 != ((raw_pid >> 7) & 1)) {
        return false;
    }
    *out_pid = raw_pid & 0x3F;
    return true;
}

static uint16_t read_u16_le(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static void write_u16_le(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)((v >> 8) & 0xFF);
}

static bool decode_temp_c(uint16_t raw, float *out_c)
{
    if (raw == 0x0000 || raw == 0x0AAA || raw == 0xAAAA || raw < 2230 || raw > 5000) {
        return false;
    }
    *out_c = ((float)raw / 10.0f) - 273.0f;
    return true;
}

static uint16_t encode_temp_c(uint8_t temp_c)
{
    if (temp_c < 5) return 0x0000;
    return (uint16_t)(((uint32_t)temp_c + 273U) * 10U);
}

static uint16_t encode_water_temp(uint8_t water_mode)
{
    switch (water_mode) {
        case TRUMA_WATER_ECO:   return (40 + 273) * 10;   /* 3130 */
        case TRUMA_WATER_HOT:   return (60 + 273) * 10;   /* 3330 */
        case TRUMA_WATER_BOOST: return (200 + 273) * 10;  /* 4730 */
        default:                return 0x0000;
    }
}

static uint8_t decode_water_temp(uint16_t raw)
{
    if (raw == 0 || raw == 0x0AAA || raw == 0xAAAA) return TRUMA_WATER_OFF;
    float c = ((float)raw / 10.0f) - 273.0f;
    if (c >= 150.0f) return TRUMA_WATER_BOOST;
    if (c >= 50.0f)  return TRUMA_WATER_HOT;
    if (c >= 30.0f)  return TRUMA_WATER_ECO;
    return TRUMA_WATER_OFF;
}

static bool tx_queue_push(const uint8_t frame[8])
{
    /* Never drop a queued frame to make room. Callers that build a heater
     * upload check tx_queue_space() first so a 7-frame upload is all-or-nothing. */
    if (s_tx_count >= TX_QUEUE_CAP) {
        event_log_add("LIN", "TX queue full, frame not queued");
        return false;
    }
    memcpy(s_tx_frames[s_tx_tail], frame, 8);
    s_tx_heater[s_tx_tail] = false;
    s_tx_tail = (s_tx_tail + 1) % TX_QUEUE_CAP;
    s_tx_count++;
    return true;
}

static size_t tx_queue_space(void)
{
    return TX_QUEUE_CAP - s_tx_count;
}

static bool tx_queue_pop(uint8_t out[8])
{
    if (s_tx_count == 0) return false;
    memcpy(out, s_tx_frames[s_tx_head], 8);
    s_tx_head = (s_tx_head + 1) % TX_QUEUE_CAP;
    s_tx_count--;
    if (s_tx_count == 0) s_heater_frames_queued = false;
    return true;
}

static void notify_state_change(void)
{
    if (!s_on_change) return;
    truma_state_t snap;
    truma_lin_get_state(&snap);
    s_on_change(&snap);
}

static bool heaters_equal_want_locked(void)
{
    return s_want_heater.target_temp_room_c == s_state.target_temp_room_c &&
           s_want_heater.heating_mode == s_state.heating_mode &&
           s_want_heater.target_temp_water_c == s_state.target_temp_water_c &&
           s_want_heater.energy_mix == s_state.energy_mix &&
           s_want_heater.el_power_level_w == s_state.el_power_level_w;
}

static void adopt_actual_locked(void)
{
    s_want_heater.pending = false;
    s_want_heater.fetched = false;
    s_want_heater.submitted = false;
    s_want_heater.retries = 0;
    s_want_heater.changed = 0;
    s_want_heater.target_temp_room_c = s_state.target_temp_room_c;
    s_want_heater.heating_mode = s_state.heating_mode;
    s_want_heater.target_temp_water_c = s_state.target_temp_water_c;
    s_want_heater.energy_mix = s_state.energy_mix;
    s_want_heater.el_power_level_w = s_state.el_power_level_w;
    s_want_heater.seeded = s_state.has_status;
    s_state.heater_update_pending = false;
}

/* Only the LIN task touches the TX queue. */
static void drop_queued_heater_frames(void)
{
    uint8_t keep[TX_QUEUE_CAP][8];
    bool tags[TX_QUEUE_CAP];
    size_t n = 0;
    for (size_t i = 0; i < s_tx_count; i++) {
        size_t idx = (s_tx_head + i) % TX_QUEUE_CAP;
        if (!s_tx_heater[idx]) {
            memcpy(keep[n], s_tx_frames[idx], 8);
            tags[n++] = false;
        }
    }
    s_tx_head = 0;
    s_tx_count = n;
    s_tx_tail = n % TX_QUEUE_CAP;
    for (size_t i = 0; i < n; i++) {
        memcpy(s_tx_frames[i], keep[i], 8);
        s_tx_heater[i] = tags[i];
    }
    s_heater_frames_queued = false;
}

static void heater_values_locked(uint16_t v[5])
{
    v[0] = s_state.target_temp_room_c;
    v[1] = s_state.heating_mode;
    v[2] = s_state.target_temp_water_c;
    v[3] = s_state.energy_mix;
    v[4] = s_state.el_power_level_w;
}

/* Accept the result of our own upload; any other change came from the CP Plus
 * panel and cancels the pending command and all remaining retries. */
static bool reconcile_heater_locked(const uint16_t before[5], bool had_status)
{
    uint16_t now[5];
    heater_values_locked(now);
    uint16_t want[5] = {
        s_want_heater.target_temp_room_c, s_want_heater.heating_mode,
        s_want_heater.target_temp_water_c, s_want_heater.energy_mix,
        s_want_heater.el_power_level_w
    };
    bool changed = had_status && memcmp(before, now, sizeof(now)) != 0;
    bool panel = false;
    if (changed && s_want_heater.pending && s_want_heater.seeded) {
        for (int i = 0; i < 5; i++) {
            if (now[i] == before[i]) continue;
            if (!s_want_heater.submitted || now[i] != s_uploaded[i]) {
                /* A newer combined command may not have been uploaded yet. */
                if (!(s_want_heater.submitted && now[i] == want[i])) panel = true;
            }
        }
    }
    if (panel) {
        drop_queued_heater_frames();
        adopt_actual_locked();
        for (int i = 0; i < DIAG_HISTORY; i++) {
            if (s_diag_changes[i].used && s_diag_changes[i].reflected_ms < 0)
                s_diag_changes[i].superseded = true;
        }
    } else if (!s_want_heater.pending) {
        adopt_actual_locked();
    } else if (s_want_heater.seeded && heaters_equal_want_locked()) {
        adopt_actual_locked();
    }
    return panel;
}

static void hex_bytes(char *out, size_t cap, const uint8_t *data, size_t len)
{
    size_t n = 0;
    out[0] = 0;
    for (size_t i = 0; i < len && n + 3 < cap; i++)
        n += (size_t)snprintf(out + n, cap - n, i ? " %02X" : "%02X", data[i]);
}

/* ---------------------------------------------------------------- protocol */

static void handle_status_download(const uint8_t *buf, size_t len)
{
    if (len < sizeof(STATUS_PREAMBLE) + 4) return;
    if (memcmp(buf, STATUS_PREAMBLE, sizeof(STATUS_PREAMBLE)) != 0) {
        ESP_LOGW(TAG, "0xBB download preamble mismatch");
        return;
    }

    const uint8_t *hdr = buf + sizeof(STATUS_PREAMBLE);
    uint8_t cmd_len = hdr[0];
    uint8_t cmd_id  = hdr[1];
    uint8_t counter = hdr[2];
    const uint8_t *payload = hdr + 4;
    size_t payload_avail = len - (sizeof(STATUS_PREAMBLE) + 4);
    (void)cmd_len;

    if (cmd_id == 0x0D) {
        xSemaphoreTake(s_mtx, portMAX_DELAY);
        s_cmd_counter = counter;
        xSemaphoreGive(s_mtx);
        ESP_LOGD(TAG, "Command counter sync: %u", counter);
        return;
    }

    if (cmd_id == 0x33 && payload_avail >= 19) {
        uint16_t raw_tgt_room  = read_u16_le(payload + 0);
        uint8_t  heat_mode     = payload[2];
        uint8_t  u3            = payload[3];
        uint16_t el_pwr        = read_u16_le(payload + 4);
        uint16_t raw_tgt_water = read_u16_le(payload + 6);
        uint8_t  e_mix         = payload[10];
        uint16_t raw_cur_water = read_u16_le(payload + 12);
        uint16_t raw_cur_room  = read_u16_le(payload + 14);
        uint8_t  op_status     = payload[16];
        /* 0x33 bytes 17-18 are a numeric code only; W/E class is determined
         * from the Truma fault table in notifications.c. */
        uint16_t err_code      = (uint16_t)payload[18] * 100U + payload[17];

        float cur_room = 0.0f, cur_water = 0.0f, tgt_room_f = 0.0f;
        bool cur_room_ok  = decode_temp_c(raw_cur_room, &cur_room);
        bool cur_water_ok = decode_temp_c(raw_cur_water, &cur_water);
        bool tgt_room_ok  = decode_temp_c(raw_tgt_room, &tgt_room_f);

        xSemaphoreTake(s_mtx, portMAX_DELAY);
        bool first = !s_state.has_status;
        uint16_t before[5], after[5];
        heater_values_locked(before);
        s_status_count++;
        hex_bytes(s_raw_33, sizeof(s_raw_33), payload, payload_avail < 20 ? payload_avail : 20);
        s_state.has_status = true;
        s_raw_u3 = u3;
        s_state.target_temp_room_c = tgt_room_ok ? (uint8_t)lroundf(tgt_room_f) : 0;
        s_state.heating_mode = heat_mode;
        s_state.el_power_level_w = el_pwr;
        s_state.target_temp_water_c = decode_water_temp(raw_tgt_water);
        s_state.energy_mix = e_mix;
        if (cur_room_ok) {
            s_state.room_temp_valid = true;
            s_state.current_temp_room_c = cur_room;
        }
        if (cur_water_ok) {
            s_state.water_temp_valid = true;
            s_state.current_temp_water_c = cur_water;
        }
        s_state.operating_status = op_status;
        s_state.error_code = err_code;
        s_diag_last_status = diag_now();
        if (s_want_heater.pending && !s_want_heater.seeded) {
            /* First status after a command that arrived before any 0x33.
             * Fill every field the user did not set from the real heater state. */
            if (!(s_want_heater.changed & WANT_ROOM))
                s_want_heater.target_temp_room_c = s_state.target_temp_room_c;
            if (!(s_want_heater.changed & WANT_FAN))
                s_want_heater.heating_mode = s_state.heating_mode;
            if (!(s_want_heater.changed & WANT_WATER))
                s_want_heater.target_temp_water_c = s_state.target_temp_water_c;
            if (!(s_want_heater.changed & WANT_ENERGY))
                s_want_heater.energy_mix = s_state.energy_mix;
            if (!(s_want_heater.changed & WANT_POWER))
                s_want_heater.el_power_level_w = s_state.el_power_level_w;
            s_want_heater.seeded = true;
            s_want_heater.changed = 0;
        }
        bool panel = reconcile_heater_locked(before, !first);
        heater_values_locked(after);
        for (unsigned n = 0; n < DIAG_HISTORY; n++) {
            diag_change_t *c = &s_diag_changes[(s_diag_next + n) % DIAG_HISTORY];
            if (!c->used || c->fetched_ms < 0 || c->reflected_ms >= 0) continue;
            if (c->room == s_state.target_temp_room_c && c->fan == s_state.heating_mode &&
                c->water == s_state.target_temp_water_c && c->energy == s_state.energy_mix &&
                c->power == s_state.el_power_level_w) {
                c->reflected_ms = s_diag_last_status;
                c->superseded = false;
                strlcpy(s_diag_last_applied, c->command, sizeof(s_diag_last_applied));
                s_diag_last_applied_ms = s_diag_last_status;
                event_log_add("DIAG", "0x33 reflected command after %lld ms (fetched %lld ms)",
                              (long long)(c->reflected_ms - c->queued_ms),
                              (long long)(c->fetched_ms - c->queued_ms));
            }
        }
        xSemaphoreGive(s_mtx);

        if (panel) {
            event_log_add("LIN", "CP Plus panel changed settings; cancelled pending heater update");
        }
        if (!first && memcmp(before, after, sizeof(before)) != 0) {
            event_log_add("LIN", "0x33 settings: room=%u fan=%u water=%u energy=%u power=%u",
                          after[0], after[1], after[2], after[3], after[4]);
        }
        if (first) {
            event_log_add("LIN", "CP Plus 0x33 status received: room=%.1fC water=%.1fC",
                          cur_room_ok ? cur_room : 0.0f, cur_water_ok ? cur_water : 0.0f);
        }
        notify_state_change();
        return;
    }

    if (cmd_id == 0x15 && payload_avail >= 10) {
        xSemaphoreTake(s_mtx, portMAX_DELAY);
        s_state.has_clock = true;
        s_state.clock_hour   = payload[0];
        s_state.clock_min    = payload[1];
        s_state.clock_sec    = payload[2];
        s_clk_d3             = payload[5];
        s_state.clock_mode   = payload[6];
        s_state.clock_source = payload[7];
        s_clk_d4             = payload[8];
        s_clk_d5             = payload[9];
        xSemaphoreGive(s_mtx);
        notify_state_change();
        return;
    }
}

static void handle_upload_request(void)
{
    uint8_t send_buf[38];
    memset(send_buf, 0, sizeof(send_buf));
    memcpy(send_buf, STATUS_PREAMBLE, sizeof(STATUS_PREAMBLE));

    bool built = false;
    bool is_heater = false;

    xSemaphoreTake(s_mtx, portMAX_DELAY);
    if (s_want_heater.pending && s_state.has_status && s_want_heater.seeded &&
        !s_heater_frames_queued && !s_want_heater.fetched) {
        s_cmd_counter = (uint8_t)((s_cmd_counter + 1) % 0xFF);
        uint8_t *p = send_buf + sizeof(STATUS_PREAMBLE);
        p[0] = 0x0C; /* write_len = 12 bytes */
        p[1] = 0x32; /* cid_write = 0x33 - 1 */
        p[2] = s_cmd_counter;

        uint8_t *d = p + 4;
        write_u16_le(d + 0, encode_temp_c(s_want_heater.target_temp_room_c));
        d[2] = s_want_heater.heating_mode;
        d[3] = s_raw_u3;
        write_u16_le(d + 4, s_want_heater.el_power_level_w);
        write_u16_le(d + 6, encode_water_temp(s_want_heater.target_temp_water_c));
        write_u16_le(d + 8, s_want_heater.el_power_level_w);
        d[10] = s_want_heater.energy_mix;
        d[11] = s_want_heater.energy_mix;

        /* Checksum over preamble[8..9] + [write_len, cid_write, counter] + payload[0..11] */
        uint8_t cs_in[2 + 3 + 12];
        cs_in[0] = STATUS_PREAMBLE[8];
        cs_in[1] = STATUS_PREAMBLE[9];
        cs_in[2] = p[0];
        cs_in[3] = p[1];
        cs_in[4] = p[2];
        memcpy(cs_in + 5, d, 12);
        p[3] = lin_checksum(cs_in, sizeof(cs_in));

        /* Keep pending until 0x33 reflects the wanted state. */
        s_want_heater.fetched = true;
        s_want_heater.submitted = true;
        s_uploaded[0] = s_want_heater.target_temp_room_c;
        s_uploaded[1] = s_want_heater.heating_mode;
        s_uploaded[2] = s_want_heater.target_temp_water_c;
        s_uploaded[3] = s_want_heater.energy_mix;
        s_uploaded[4] = s_want_heater.el_power_level_w;
        s_want_heater.fetched_ms = diag_now();
        s_diag_last_fetch = diag_now();
        for (int i = 0; i < DIAG_HISTORY; i++) {
            diag_change_t *c = &s_diag_changes[i];
            if (c->used && c->fetched_ms < 0) {
                c->fetched_ms = s_diag_last_fetch;
                c->room = s_want_heater.target_temp_room_c;
                c->fan = s_want_heater.heating_mode;
                c->water = s_want_heater.target_temp_water_c;
                c->energy = s_want_heater.energy_mix;
                c->power = s_want_heater.el_power_level_w;
            }
        }
        built = true;
        is_heater = true;
    } else if (s_want_clock.pending) {
        s_cmd_counter = (uint8_t)((s_cmd_counter + 1) % 0xFF);
        uint8_t *p = send_buf + sizeof(STATUS_PREAMBLE);
        p[0] = 0x0A; /* write_len = 10 bytes */
        p[1] = 0x14; /* cid_write = 0x15 - 1 */
        p[2] = s_cmd_counter;

        uint8_t *d = p + 4;
        d[0] = s_want_clock.hour;
        d[1] = s_want_clock.minute;
        d[2] = s_want_clock.second;
        d[3] = 0x01; /* display_1 */
        d[4] = 0x01; /* display_2 */
        d[5] = s_clk_d3;
        d[6] = s_want_clock.mode; /* clock_mode 0 = 24h, 1 = 12h */
        d[7] = 0x02; /* clock_source = set by message */
        d[8] = s_clk_d4;
        d[9] = s_clk_d5;

        uint8_t cs_in[2 + 3 + 10];
        cs_in[0] = STATUS_PREAMBLE[8];
        cs_in[1] = STATUS_PREAMBLE[9];
        cs_in[2] = p[0];
        cs_in[3] = p[1];
        cs_in[4] = p[2];
        memcpy(cs_in + 5, d, 10);
        p[3] = lin_checksum(cs_in, sizeof(cs_in));

        s_want_clock.pending = false;
        s_state.clock_update_pending = false;
        s_diag_clock_fetched = diag_now();
        snprintf(s_diag_clock_sent, sizeof(s_diag_clock_sent), "%02u:%02u:%02u %s",
                 (unsigned)s_want_clock.hour, (unsigned)s_want_clock.minute,
                 (unsigned)s_want_clock.second, s_want_clock.mode ? "12h" : "24h");
        built = true;
    }
    xSemaphoreGive(s_mtx);

    if (!built) return;

    if (tx_queue_space() < 7) {
        event_log_add("LIN", "TX queue has no room for 7-frame upload, will retry");
        if (is_heater) {
            xSemaphoreTake(s_mtx, portMAX_DELAY);
            s_want_heater.fetched = false;
            xSemaphoreGive(s_mtx);
        }
        return;
    }

    uint8_t f[8];
    f[0] = s_nad; f[1] = 0x10; f[2] = 0x29; f[3] = 0xFA;
    f[4] = 0x00;  f[5] = 0x1F; f[6] = 0x00; f[7] = 0x1E;
    size_t idx = s_tx_tail;
    if (tx_queue_push(f)) s_tx_heater[idx] = is_heater;

    for (int i = 0; i < 6; i++) {
        f[0] = s_nad; f[1] = (uint8_t)(0x21 + i);
        memcpy(f + 2, send_buf + 2 + i * 6, 6);
        idx = s_tx_tail;
        if (tx_queue_push(f)) s_tx_heater[idx] = is_heater;
    }

    if (is_heater) {
        s_heater_frames_queued = true;
        s_heater_frames_left = 7;
    }
    event_log_add("LIN", "Queued %s upload to CP Plus (7 frames)", is_heater ? "heater 0x32" : "clock 0x14");
    notify_state_change();
}

static void handle_transport_m2s(const uint8_t data[8])
{
    uint8_t nad = data[0];
    uint8_t pci_type = data[1] >> 4;

    if (pci_type == 0x0) {
        /* Single frame */
        uint8_t sid = data[2];
        if (sid == 0xB2 && memcmp(data + 4, TRUMA_IDENTIFIER, 4) == 0) {
            uint8_t resp[8] = { s_nad, 0x06, 0xF2, 0x17, 0x46, 0x00, 0x1F, 0x00 };
            tx_queue_push(resp);
            ESP_LOGD(TAG, "0xB2 Read-by-ID -> queued 0xF2");
        } else if (sid == 0xB0 && memcmp(data + 3, TRUMA_IDENTIFIER, 4) == 0) {
            xSemaphoreTake(s_mtx, portMAX_DELAY);
            s_nad = data[7];
            s_diag_nad_assigned = true;
            xSemaphoreGive(s_mtx);
            uint8_t resp[8] = { s_nad, 0x01, 0xF0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
            tx_queue_push(resp);
            xSemaphoreTake(s_mtx, portMAX_DELAY);
            s_state.cp_plus_registered = true;
            xSemaphoreGive(s_mtx);
            event_log_add("LIN", "CP Plus Init complete (Assign NAD=0x%02X)", s_nad);
            notify_state_change();
        } else if ((nad == s_nad || nad == LIN_NAD_BROADCAST) &&
                   sid == 0xB9 && data[3] == 0x00 && data[4] == 0x1F) {
            uint8_t resp[8] = { s_nad, 0x02, 0xF9, 0x00, 0xFF, 0xFF, 0xFF, 0xFF };
            tx_queue_push(resp);
        }
    } else if (pci_type == 0x1) {
        /* First frame */
        if (nad != s_nad && nad != LIN_NAD_BROADCAST) return;
        size_t total_len = (((size_t)(data[1] & 0x0F) << 8) | data[2]) - 1;
        uint8_t sid = data[3];
        if ((sid == 0xBB || sid == 0xBA) && data[4] == 0x00 && data[5] == 0x1F) {
            s_reasm_sid = sid;
            s_reasm_expected = (total_len >= 2) ? (total_len - 2) : 0;
            if (s_reasm_expected > REASM_MAX_LEN) s_reasm_expected = REASM_MAX_LEN;
            s_reasm_len = 0;
            s_reasm_buf[s_reasm_len++] = data[6];
            s_reasm_buf[s_reasm_len++] = data[7];
            s_reasm_active = true;
        }
    } else if (pci_type == 0x2 && s_reasm_active) {
        /* Consecutive frame */
        if (nad != s_nad && nad != LIN_NAD_BROADCAST) return;
        for (int i = 2; i < 8 && s_reasm_len < REASM_MAX_LEN; i++) {
            s_reasm_buf[s_reasm_len++] = data[i];
        }
        if (s_reasm_len >= s_reasm_expected) {
            s_reasm_active = false;
            if (s_reasm_sid == 0xBB) {
                uint8_t ack[8] = { s_nad, 0x01, 0xFB, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
                tx_queue_push(ack);
                handle_status_download(s_reasm_buf, s_reasm_len);
            } else if (s_reasm_sid == 0xBA) {
                handle_upload_request();
            }
        }
    }
}

static void handle_passive_pid(uint8_t pid, const uint8_t data[8])
{
    if (pid == 0x20) {
        xSemaphoreTake(s_mtx, portMAX_DELAY);
        s_last_20 = diag_now();
        hex_bytes(s_raw_20, sizeof(s_raw_20), data, 8);
        xSemaphoreGive(s_mtx);
    } else if (pid == 0x21) {
        uint16_t raw_room  = (uint16_t)data[0] | ((uint16_t)(data[1] & 0x0F) << 8);
        uint16_t raw_water = ((uint16_t)data[2] << 4) | ((uint16_t)(data[1] & 0xF0) >> 4);
        float room_c = 0.0f, water_c = 0.0f;
        bool r_ok = decode_temp_c(raw_room, &room_c);
        bool w_ok = decode_temp_c(raw_water, &water_c);
        if (r_ok || w_ok) {
            bool changed = false;
            xSemaphoreTake(s_mtx, portMAX_DELAY);
            if (r_ok) {
                changed |= !s_state.room_temp_valid || s_state.current_temp_room_c != room_c;
                s_state.room_temp_valid = true;
                s_state.current_temp_room_c = room_c;
            }
            if (w_ok) {
                changed |= !s_state.water_temp_valid || s_state.current_temp_water_c != water_c;
                s_state.water_temp_valid = true;
                s_state.current_temp_water_c = water_c;
            }
            xSemaphoreGive(s_mtx);
            if (changed) notify_state_change();
        }
    } else if (pid == 0x22) {
        float v = (float)data[0] / 10.0f;
        if (v > 5.0f && v < 20.0f) {
            xSemaphoreTake(s_mtx, portMAX_DELAY);
            s_state.voltage_valid = true;
            s_state.supply_voltage_v = v;
            xSemaphoreGive(s_mtx);
        }
    }
}

static void lin_send_response(uint8_t raw_pid, uint8_t pid, const uint8_t data[8])
{
    uint8_t tx[9];
    memcpy(tx, data, 8);
    if (pid == LIN_PID_M2S || pid == LIN_PID_S2M) {
        tx[8] = lin_checksum(data, 8);
    } else {
        uint8_t cs_in[9];
        cs_in[0] = raw_pid;
        memcpy(cs_in + 1, data, 8);
        tx[8] = lin_checksum(cs_in, 9);
    }

    uart_write_bytes(LIN_UART_NUM, (const char *)tx, sizeof(tx));
    uart_wait_tx_done(LIN_UART_NUM, pdMS_TO_TICKS(30));

    /* Echo of these 9 bytes is skipped by the RX parser, and only while the
     * bytes match what we sent. A missing echo therefore cannot eat the next frame. */
    memcpy(s_echo_expect, tx, sizeof(s_echo_expect));
    s_echo_len = sizeof(s_echo_expect);
    s_echo_pos = 0;
    s_echo_until_ms = diag_now() + 20;

    xSemaphoreTake(s_mtx, portMAX_DELAY);
    s_state.tx_frames++;
    diag_count_locked(true);
    xSemaphoreGive(s_mtx);
}

/* ---------------------------------------------------------------- UART task */

typedef enum {
    RX_WAIT_BREAK = 0,
    RX_WAIT_SYNC,
    RX_WAIT_PID,
    RX_WAIT_DATA,
} rx_phase_t;


static void heater_confirm_tick(void)
{
    bool failed = false;
    bool retry = false;
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    if (s_want_heater.pending && s_want_heater.fetched && s_want_heater.seeded &&
        !s_heater_frames_queued &&
        (diag_now() - s_want_heater.fetched_ms) > HEATER_CONFIRM_TIMEOUT_MS) {
        if (s_want_heater.retries < HEATER_MAX_RETRIES) {
            s_want_heater.retries++;
            s_want_heater.fetched = false;
            retry = true;
        } else {
            adopt_actual_locked();
            failed = true;
        }
    }
    xSemaphoreGive(s_mtx);
    if (retry) event_log_add("LIN", "Heater update not reflected by 0x33, retrying");
    if (failed) event_log_add("LIN", "Heater update failed: 0x33 did not reflect it after retries");
}


/* ---------------------------------------------------------------- demo mode */
static bool s_demo_active = false;
static volatile int s_demo_simulation = 0;
static int64_t s_demo_last_tick_ms = 0;

static void demo_update_op_status_locked(void)
{
    float wtgt = (s_state.target_temp_water_c == TRUMA_WATER_ECO) ? 40.0f
               : (s_state.target_temp_water_c == TRUMA_WATER_HOT ||
                  s_state.target_temp_water_c == TRUMA_WATER_BOOST) ? 60.0f : 0.0f;
    bool need_room = (s_state.target_temp_room_c >= 5 &&
                      s_state.current_temp_room_c < (float)s_state.target_temp_room_c);
    bool need_water = (wtgt > 0.0f && s_state.current_temp_water_c < wtgt);
    if (need_room || need_water) {
        s_state.operating_status = 5;
    } else if (s_state.target_temp_room_c >= 5 || wtgt > 0.0f || s_state.heating_mode != TRUMA_FAN_OFF) {
        s_state.operating_status = 2;
    } else {
        s_state.operating_status = 0;
    }
}

static bool demo_step(void)
{
    bool want_demo = app_config_is_demo_mode();
    int64_t now = esp_timer_get_time() / 1000;

    if (!want_demo) {
        s_demo_simulation = 0;
        if (s_demo_active) {
            s_demo_active = false;
            xSemaphoreTake(s_mtx, portMAX_DELAY);
            memset(&s_state, 0, sizeof(s_state));
            s_want_heater.pending = false;
            s_want_clock.pending = false;
            xSemaphoreGive(s_mtx);
            uart_flush_input(LIN_UART_NUM);
            xQueueReset(s_uart_queue);
            event_log_add("DEMO", "Demo mode disabled; returning to live LIN");
            notify_state_change();
        }
        return false;
    }

    bool notify = false;
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    if (!s_demo_active) {
        app_config_t cfg;
        app_config_get(&cfg);
        s_demo_active = true;
        s_demo_last_tick_ms = now;
        memset(&s_state, 0, sizeof(s_state));
        s_state.lin_alive = true;
        s_state.cp_plus_registered = true;
        s_state.has_status = true;
        s_state.has_clock = true;
        s_state.room_temp_valid = true;
        s_state.current_temp_room_c = 18.5f;
        s_state.water_temp_valid = true;
        s_state.current_temp_water_c = 28.0f;
        s_state.voltage_valid = true;
        s_state.supply_voltage_v = 13.2f;
        s_state.target_temp_room_c = cfg.last_room_target_c >= 5 ? cfg.last_room_target_c : 20;
        s_state.heating_mode = TRUMA_FAN_ECO;
        s_state.target_temp_water_c = TRUMA_WATER_ECO;
        s_state.energy_mix = TRUMA_MIX_GAS;
        s_state.el_power_level_w = 0;
        s_state.error_code = 0;
        s_state.last_rx_ms = now;
        s_want_heater.pending = false;
        s_want_clock.pending = false;
        demo_update_op_status_locked();
        notify = true;
        xSemaphoreGive(s_mtx);
        event_log_add("DEMO", "Demo mode enabled (simulated Truma Combi, LIN paused)");
        notify_state_change();
        return true;
    }

    if (s_want_heater.pending) {
        s_state.target_temp_room_c  = s_want_heater.target_temp_room_c;
        s_state.heating_mode        = s_want_heater.heating_mode;
        s_state.target_temp_water_c = s_want_heater.target_temp_water_c;
        s_state.energy_mix          = s_want_heater.energy_mix;
        s_state.el_power_level_w    = s_want_heater.el_power_level_w;
        s_want_heater.pending = false;
        s_state.heater_update_pending = false;
        demo_update_op_status_locked();
        notify = true;
    }
    if (s_want_clock.pending) {
        s_state.clock_hour = s_want_clock.hour;
        s_state.clock_min  = s_want_clock.minute;
        s_state.clock_sec  = s_want_clock.second;
        s_state.clock_mode = s_want_clock.mode;
        s_want_clock.pending = false;
        s_state.clock_update_pending = false;
        notify = true;
    }

    if (now - s_demo_last_tick_ms >= 1000) {
        s_demo_last_tick_ms = now;
        s_state.last_rx_ms = now;
        s_state.lin_alive = true;

        float old_r = s_state.current_temp_room_c;
        float old_w = s_state.current_temp_water_c;
        uint8_t old_op = s_state.operating_status;

        if (s_state.target_temp_room_c >= 5 && s_state.current_temp_room_c < (float)s_state.target_temp_room_c) {
            float step = (s_state.heating_mode == TRUMA_FAN_HIGH) ? 0.25f : 0.15f;
            s_state.current_temp_room_c += step;
            if (s_state.current_temp_room_c > (float)s_state.target_temp_room_c)
                s_state.current_temp_room_c = (float)s_state.target_temp_room_c;
        } else if (s_state.current_temp_room_c > 16.0f) {
            s_state.current_temp_room_c -= 0.03f;
            if (s_state.current_temp_room_c < 16.0f) s_state.current_temp_room_c = 16.0f;
        }

        float wtgt = (s_state.target_temp_water_c == TRUMA_WATER_ECO) ? 40.0f
                   : (s_state.target_temp_water_c == TRUMA_WATER_HOT ||
                      s_state.target_temp_water_c == TRUMA_WATER_BOOST) ? 60.0f : 0.0f;
        if (wtgt > 0.0f && s_state.current_temp_water_c < wtgt) {
            float step = (s_state.target_temp_water_c == TRUMA_WATER_BOOST) ? 0.8f : 0.4f;
            s_state.current_temp_water_c += step;
            if (s_state.current_temp_water_c > wtgt) s_state.current_temp_water_c = wtgt;
        } else if (s_state.current_temp_water_c > 22.0f) {
            s_state.current_temp_water_c -= 0.03f;
            if (s_state.current_temp_water_c < 22.0f) s_state.current_temp_water_c = 22.0f;
        }

        time_t tnow = time(NULL);
        if (tnow > 1700000000) {
            struct tm lt;
            localtime_r(&tnow, &lt);
            s_state.clock_hour = (uint8_t)lt.tm_hour;
            s_state.clock_min  = (uint8_t)lt.tm_min;
            s_state.clock_sec  = (uint8_t)lt.tm_sec;
        }

        demo_update_op_status_locked();
        if (old_r != s_state.current_temp_room_c || old_w != s_state.current_temp_water_c ||
            old_op != s_state.operating_status) {
            notify = true;
        }
    }
    xSemaphoreGive(s_mtx);
    if (notify) notify_state_change();
    return true;
}

static void lin_uart_task(void *arg)
{
    (void)arg;
    rx_phase_t phase = RX_WAIT_BREAK;
    uint8_t cur_raw_pid = 0;
    uint8_t cur_pid = 0;
    uint8_t frame_buf[9];
    size_t frame_pos = 0;
    uart_event_t ev;
    uint8_t rx_chunk[64];

    s_lin_task_running = true;
    esp_err_t wdt_err = esp_task_wdt_add(NULL);
    if (wdt_err != ESP_OK) ESP_LOGW(TAG, "LIN watchdog subscribe: %s", esp_err_to_name(wdt_err));
    for (;;) {
        esp_task_wdt_reset();
        if (demo_step()) {
            uart_flush_input(LIN_UART_NUM);
            xQueueReset(s_uart_queue);
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }
        heater_confirm_tick();
        if (xQueueReceive(s_uart_queue, &ev, pdMS_TO_TICKS(500)) != pdTRUE) {
            /* Timeout: update lin_alive flag if bus went silent */
            int64_t now = esp_timer_get_time() / 1000;
            bool changed = false;
            xSemaphoreTake(s_mtx, portMAX_DELAY);
            if (s_state.lin_alive && (now - s_state.last_rx_ms) > LIN_ALIVE_TIMEOUT_MS) {
                s_state.lin_alive = false;
                s_diag_quiet++;
                changed = true;
            }
            xSemaphoreGive(s_mtx);
            if (changed) {
                event_log_add("LIN", "LIN bus quiet (>10 s)");
                notify_state_change();
            }
            continue;
        }

        esp_task_wdt_reset();
        if (ev.type == UART_BREAK) {
            phase = RX_WAIT_SYNC;
            frame_pos = 0;
            continue;
        }

        if (ev.type == UART_FRAME_ERR) { xSemaphoreTake(s_mtx, portMAX_DELAY); s_diag_frame_err++; xSemaphoreGive(s_mtx); continue; }
        if (ev.type == UART_PARITY_ERR) { xSemaphoreTake(s_mtx, portMAX_DELAY); s_diag_parity_err++; xSemaphoreGive(s_mtx); continue; }

        if (ev.type == UART_FIFO_OVF || ev.type == UART_BUFFER_FULL) {
            xSemaphoreTake(s_mtx, portMAX_DELAY);
            s_diag_overflow++;
            xSemaphoreGive(s_mtx);
            uart_flush_input(LIN_UART_NUM);
            xQueueReset(s_uart_queue);
            phase = RX_WAIT_BREAK;
            continue;
        }

        if (ev.type != UART_DATA) continue;

        size_t to_read = ev.size > sizeof(rx_chunk) ? sizeof(rx_chunk) : ev.size;
        int n = uart_read_bytes(LIN_UART_NUM, rx_chunk, to_read, 0);
        for (int i = 0; i < n; i++) {
            uint8_t b = rx_chunk[i];

            if (s_echo_len > 0) {
                if (diag_now() > s_echo_until_ms) {
                    s_echo_len = 0;
                } else if (b == s_echo_expect[s_echo_pos]) {
                    s_echo_pos++;
                    if (s_echo_pos >= s_echo_len) s_echo_len = 0;
                    continue;
                } else {
                    /* Not our echo: keep this byte as received bus data. */
                    s_echo_len = 0;
                }
            }

            if (phase == RX_WAIT_BREAK) {
                /* Fallback sync if break was received as 0x00 byte */
                if (b == 0x00) phase = RX_WAIT_SYNC;
                continue;
            }

            if (phase == RX_WAIT_SYNC) {
                if (b == 0x55) {
                    phase = RX_WAIT_PID;
                } else if (b != 0x00) {
                    phase = RX_WAIT_BREAK;
                }
                continue;
            }

            if (phase == RX_WAIT_PID) {
                uint8_t pid = 0;
                if (!lin_check_pid_parity(b, &pid)) {
                    phase = RX_WAIT_BREAK;
                    continue;
                }
                cur_raw_pid = b;
                cur_pid = pid;
                frame_pos = 0;

                int64_t now = esp_timer_get_time() / 1000;
                bool became_alive = false;
                bool became_reg = false;
                xSemaphoreTake(s_mtx, portMAX_DELAY);
                if (!s_state.lin_alive) {
                    s_state.lin_alive = true;
                    became_alive = true;
                }
                s_state.last_rx_ms = now;
                if (pid == LIN_PID_INET_POLL && !s_state.cp_plus_registered) {
                    s_state.cp_plus_registered = true;
                    became_reg = true;
                }
                /* FF tells CP Plus an upload is ready. After sending it, answer FE
                 * so CP Plus can send 0x33 status while confirmation is pending. */
                bool has_pending = (s_want_heater.pending && s_state.has_status && s_want_heater.seeded &&
                                    !s_want_heater.fetched) || s_want_clock.pending;
                xSemaphoreGive(s_mtx);

                if (became_alive) event_log_add("LIN", "LIN bus active");
                if (became_reg) event_log_add("LIN", "CP Plus polling iNet Box (PID 0x18)");

                if (pid == LIN_PID_INET_POLL) {
                    uint8_t resp[8] = { has_pending ? 0xFF : 0xFE, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
                    lin_send_response(cur_raw_pid, pid, resp);
                    phase = RX_WAIT_BREAK;
                    continue; /* keep later bytes in this chunk */
                } else if (pid == LIN_PID_S2M) {
                    uint8_t resp[8];
                    if (tx_queue_pop(resp)) {
                        lin_send_response(cur_raw_pid, pid, resp);
                        phase = RX_WAIT_BREAK;
                        continue;
                    }
                }
                phase = RX_WAIT_DATA;
                continue;
            }

            if (phase == RX_WAIT_DATA) {
                frame_buf[frame_pos++] = b;
                if (frame_pos == 9) {
                    uint8_t calc_cs;
                    if (cur_pid == LIN_PID_M2S || cur_pid == LIN_PID_S2M) {
                        calc_cs = lin_checksum(frame_buf, 8);
                    } else {
                        uint8_t cs_in[9];
                        cs_in[0] = cur_raw_pid;
                        memcpy(cs_in + 1, frame_buf, 8);
                        calc_cs = lin_checksum(cs_in, 9);
                    }

                    if (calc_cs == frame_buf[8]) {
                        xSemaphoreTake(s_mtx, portMAX_DELAY);
                        s_state.rx_frames++;
                        diag_count_locked(false);
                        xSemaphoreGive(s_mtx);
                        if (cur_pid == LIN_PID_M2S) {
                            handle_transport_m2s(frame_buf);
                        } else {
                            handle_passive_pid(cur_pid, frame_buf);
                        }
                    } else {
                        xSemaphoreTake(s_mtx, portMAX_DELAY);
                        s_state.checksum_errors++;
                        xSemaphoreGive(s_mtx);
                    }
                    phase = RX_WAIT_BREAK;
                }
            }
        }
    }
}

/* ---------------------------------------------------------------- public API */

esp_err_t truma_lin_start(truma_state_cb_t on_change)
{
    s_mtx = xSemaphoreCreateMutex();
    if (!s_mtx) return ESP_ERR_NO_MEM;
    s_on_change = on_change;

#if CONFIG_TRUMA_LIN_ENABLE_GPIO >= 0
    gpio_config_t en_cfg = {
        .pin_bit_mask = (1ULL << CONFIG_TRUMA_LIN_ENABLE_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&en_cfg);
    gpio_set_level(CONFIG_TRUMA_LIN_ENABLE_GPIO, 1);
#endif
#if CONFIG_TRUMA_LIN_FAULT_GPIO >= 0
    gpio_config_t fault_cfg = {
        .pin_bit_mask = (1ULL << CONFIG_TRUMA_LIN_FAULT_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&fault_cfg);
#endif

    uart_config_t ucfg = {
        .baud_rate = LIN_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(LIN_UART_NUM, 512, 256, 32, &s_uart_queue, 0));
    ESP_ERROR_CHECK(uart_param_config(LIN_UART_NUM, &ucfg));
    ESP_ERROR_CHECK(uart_set_pin(LIN_UART_NUM, CONFIG_TRUMA_LIN_TX_GPIO, CONFIG_TRUMA_LIN_RX_GPIO,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    /* MCP2004A RXD is open drain; the internal pull-up backs up the breakout's. */
    gpio_set_pull_mode(CONFIG_TRUMA_LIN_RX_GPIO, GPIO_PULLUP_ONLY);
    ESP_ERROR_CHECK(uart_set_rx_full_threshold(LIN_UART_NUM, 1));
    ESP_ERROR_CHECK(uart_set_rx_timeout(LIN_UART_NUM, 2));

    xTaskCreate(lin_uart_task, "truma_lin", 4096, NULL, 12, NULL);
    event_log_add("LIN", "LIN slave ready on UART%d (TX=GPIO%d RX=GPIO%d, 9600 8N1)",
                  (int)LIN_UART_NUM, CONFIG_TRUMA_LIN_TX_GPIO, CONFIG_TRUMA_LIN_RX_GPIO);
#if CONFIG_TRUMA_LIN_FAULT_GPIO >= 0
    event_log_add("LIN", "Transceiver FAULT/TXE (GPIO%d) at start: %s", CONFIG_TRUMA_LIN_FAULT_GPIO,
                  gpio_get_level(CONFIG_TRUMA_LIN_FAULT_GPIO) ? "high (ok)" : "LOW (fault)");
#endif
    return ESP_OK;
}


esp_err_t truma_lin_set_demo_simulation(int mode)
{
    if (mode < DEMO_SIM_NONE || mode > DEMO_SIM_LINK) return ESP_ERR_INVALID_ARG;
    if (mode != DEMO_SIM_NONE && !app_config_is_demo_mode()) return ESP_ERR_INVALID_STATE;
    s_demo_simulation = mode;
    return ESP_OK;
}

int truma_lin_demo_simulation(void)
{
    return app_config_is_demo_mode() ? s_demo_simulation : 0;
}

void truma_lin_get_state(truma_state_t *out)
{
    if (!out) return;
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    *out = s_state;
    xSemaphoreGive(s_mtx);
    int sim = truma_lin_demo_simulation();
    if (sim == DEMO_SIM_WARNING || sim == DEMO_SIM_FAULT) {
        app_config_t cfg;
        app_config_get(&cfg);
        if (sim == DEMO_SIM_WARNING) out->error_code = 255;                 /* W255 */
        else out->error_code = cfg.heater_diesel ? 560 : 517;              /* E560 / E517 */
    }
}

bool truma_lin_effective_room(uint8_t *temp)
{
    bool ok = false;
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    if (s_want_heater.pending && s_want_heater.seeded) {
        *temp = s_want_heater.target_temp_room_c;
        ok = true;
    } else if (s_state.has_status) {
        *temp = s_state.target_temp_room_c;
        ok = true;
    }
    xSemaphoreGive(s_mtx);
    return ok;
}

static void seed_want_heater_locked(void)
{
    if (s_want_heater.pending) {
        /* A later command must start from the wanted state, not a stale 0x33. */
        return;
    }
    s_want_heater.submitted = false;
    if (!s_state.has_status) {
        s_want_heater.seeded = false;
        s_want_heater.changed = 0;
        return;
    }
    s_want_heater.target_temp_room_c  = s_state.target_temp_room_c;
    s_want_heater.heating_mode        = s_state.heating_mode;
    s_want_heater.target_temp_water_c = s_state.target_temp_water_c;
    s_want_heater.energy_mix          = s_state.energy_mix;
    s_want_heater.el_power_level_w    = s_state.el_power_level_w;
    s_want_heater.seeded = true;
    s_want_heater.changed = 0;
}

static void note_want_change_locked(uint8_t bits)
{
    if (!s_want_heater.seeded) s_want_heater.changed |= bits;
    /* A new command supersedes an in-flight upload that has not been confirmed. */
    s_want_heater.fetched = false;
    s_want_heater.retries = 0;
    s_heater_frames_queued = false;
}

esp_err_t truma_lin_set_room_heat(bool on, uint8_t target_c, uint8_t fan_mode)
{
    uint8_t remember = 0;
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    seed_want_heater_locked();
    if (!on || target_c < 5) {
        if (s_want_heater.seeded) remember = s_want_heater.target_temp_room_c;
        s_want_heater.target_temp_room_c = 0;
        s_want_heater.heating_mode = TRUMA_FAN_OFF;
    } else {
        if (target_c > 30) target_c = 30;
        s_want_heater.target_temp_room_c = target_c;
        s_want_heater.heating_mode = (fan_mode == TRUMA_FAN_HIGH) ? TRUMA_FAN_HIGH : TRUMA_FAN_ECO;
    }
    note_want_change_locked(WANT_ROOM | WANT_FAN);
    s_want_heater.pending = true;
    s_state.heater_update_pending = true;
    xSemaphoreGive(s_mtx);
    if (remember >= 5 && remember <= 30) app_config_set_last_room_target(remember);
    diag_record("Room heat %s %uC fan %u", on ? "on" : "off", (unsigned)(on ? target_c : 0), (unsigned)(on ? fan_mode : 0));
    event_log_add("CMD", "Room heat -> %s (%uC, fan=%u)", on ? "ON" : "OFF",
                  on ? target_c : 0, on ? fan_mode : 0);
    notify_state_change();
    return ESP_OK;
}

esp_err_t truma_lin_set_water_mode(truma_water_mode_t mode)
{
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    seed_want_heater_locked();
    s_want_heater.target_temp_water_c = (uint8_t)mode;
    note_want_change_locked(WANT_WATER);
    s_want_heater.pending = true;
    s_state.heater_update_pending = true;
    xSemaphoreGive(s_mtx);
    diag_record("Water mode %u", (unsigned)mode);
    event_log_add("CMD", "Water mode -> %u", (unsigned)mode);
    notify_state_change();
    return ESP_OK;
}

esp_err_t truma_lin_set_fan_mode(truma_fan_mode_t fan_mode)
{
    bool diag_queued = false;
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    seed_want_heater_locked();
    if (s_want_heater.target_temp_room_c >= 5 || s_want_heater.heating_mode != TRUMA_FAN_OFF) {
        s_want_heater.heating_mode = (uint8_t)fan_mode;
        note_want_change_locked(WANT_FAN);
        s_want_heater.pending = true;
        s_state.heater_update_pending = true;
        diag_queued = true;
    }
    xSemaphoreGive(s_mtx);
    if (diag_queued) diag_record("Fan mode %u", (unsigned)fan_mode);
    event_log_add("CMD", "Fan mode -> %u", (unsigned)fan_mode);
    notify_state_change();
    return ESP_OK;
}

esp_err_t truma_lin_set_vent(bool on, uint8_t fan_mode)
{
    uint8_t remember = 0;
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    seed_want_heater_locked();
    if (s_want_heater.seeded) remember = s_want_heater.target_temp_room_c;
    s_want_heater.target_temp_room_c = 0;
    s_want_heater.heating_mode = !on ? TRUMA_FAN_OFF
                              : (fan_mode == TRUMA_FAN_HIGH) ? TRUMA_FAN_HIGH : TRUMA_FAN_ECO;
    note_want_change_locked(WANT_ROOM | WANT_FAN);
    s_want_heater.pending = true;
    s_state.heater_update_pending = true;
    xSemaphoreGive(s_mtx);
    if (remember >= 5 && remember <= 30) app_config_set_last_room_target(remember);
    diag_record("Vent %s", on ? "on" : "off");
    event_log_add("CMD", "Vent -> %s (fan=%u)", on ? "ON" : "OFF", on ? fan_mode : 0);
    notify_state_change();
    return ESP_OK;
}

esp_err_t truma_lin_set_energy(truma_energy_mix_t mix, uint16_t el_power_w)
{
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    seed_want_heater_locked();
    s_want_heater.energy_mix = (uint8_t)mix;
    s_want_heater.el_power_level_w = el_power_w;
    note_want_change_locked(WANT_ENERGY | WANT_POWER);
    s_want_heater.pending = true;
    s_state.heater_update_pending = true;
    xSemaphoreGive(s_mtx);
    diag_record("Energy mix %u, %uW", (unsigned)mix, (unsigned)el_power_w);
    event_log_add("CMD", "Energy -> mix=%u el=%uW", (unsigned)mix, (unsigned)el_power_w);
    notify_state_change();
    return ESP_OK;
}

esp_err_t truma_lin_set_clock(uint8_t hour, uint8_t minute, uint8_t second)
{
    if (hour > 23 || minute > 59 || second > 59) return ESP_ERR_INVALID_ARG;
    app_config_t cfg;
    app_config_get(&cfg);
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    s_want_clock.mode = cfg.clock_12h ? 1 : 0;
    s_want_clock.hour = hour;
    s_want_clock.minute = minute;
    s_want_clock.second = second;
    s_want_clock.pending = true;
    s_state.clock_update_pending = true;
    s_diag_clock_queued = diag_now();
    xSemaphoreGive(s_mtx);
    event_log_add("CLK", "Queued CP Plus clock sync -> %02u:%02u:%02u", hour, minute, second);
    notify_state_change();
    return ESP_OK;
}

cJSON *truma_lin_diagnostics(void)
{
    cJSON *root = cJSON_CreateObject();
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    int64_t now = diag_now(), sec = now / 1000;
    uint32_t rx = 0, tx = 0;
    for (int i = 0; i < 6; i++) {
        if (s_diag_rate[i].sec < sec && s_diag_rate[i].sec >= sec - 5) {
            rx += s_diag_rate[i].rx;
            tx += s_diag_rate[i].tx;
        }
    }
    cJSON *lin = cJSON_AddObjectToObject(root, "LIN");
    cJSON_AddBoolToObject(lin, "alive", s_state.lin_alive);
    cJSON_AddBoolToObject(lin, "registered", s_state.cp_plus_registered);
    char nad[48];
    snprintf(nad, sizeof(nad), "0x%02X (%s)", (unsigned)s_nad,
             s_diag_nad_assigned ? "assigned by CP Plus" : "default, no assign seen since boot");
    cJSON_AddStringToObject(lin, "NAD", nad);
    cJSON_AddNumberToObject(lin, "rx_frames", s_state.rx_frames);
    cJSON_AddNumberToObject(lin, "tx_frames", s_state.tx_frames);
    cJSON_AddNumberToObject(lin, "rx_frames_per_s", rx / 5.0);
    cJSON_AddNumberToObject(lin, "tx_frames_per_s", tx / 5.0);
    diagnostics_add_age(lin, "last_frame_age_s", s_state.rx_frames || s_state.last_rx_ms ? now - s_state.last_rx_ms : -1);
    cJSON_AddNumberToObject(lin, "bus_quiet_events", s_diag_quiet);
    cJSON_AddNumberToObject(lin, "checksum_errors", s_state.checksum_errors);
    cJSON_AddNumberToObject(lin, "uart_framing_errors", s_diag_frame_err);
    cJSON_AddNumberToObject(lin, "uart_parity_errors", s_diag_parity_err);
    cJSON_AddNumberToObject(lin, "uart_overflows", s_diag_overflow);
#if CONFIG_TRUMA_LIN_FAULT_GPIO >= 0
    int fault = gpio_get_level((gpio_num_t)CONFIG_TRUMA_LIN_FAULT_GPIO);
    char fs[64];
    snprintf(fs, sizeof(fs), "GPIO%d %s", CONFIG_TRUMA_LIN_FAULT_GPIO, fault ? "high (ok)" : "low");
    cJSON_AddStringToObject(lin, "FAULT_pin", fs);
#else
    cJSON_AddStringToObject(lin, "FAULT_pin", "not configured");
#endif
    diagnostics_add_age(lin, "last_0x33_status_age_s", s_diag_last_status < 0 ? -1 : now - s_diag_last_status);
    cJSON_AddNumberToObject(lin, "status_0x33_count", s_status_count);
    cJSON_AddStringToObject(lin, "last_0x33_raw", s_raw_33);
    cJSON_AddStringToObject(lin, "last_0x20_raw", s_raw_20);
    diagnostics_add_age(lin, "last_0x20_broadcast_age_s", s_last_20 < 0 ? -1 : now - s_last_20);

    cJSON *up = cJSON_AddObjectToObject(root, "Updates");
    cJSON_AddBoolToObject(up, "heater_update_pending", s_want_heater.pending);
    diag_change_t *last = s_diag_next ? &s_diag_changes[(s_diag_next - 1) % DIAG_HISTORY] : NULL;
    diagnostics_add_age(up, "last_command_queued_age_s", last ? now - last->queued_ms : -1);
    diagnostics_add_age(up, "last_command_fetched_age_s", last && last->fetched_ms >= 0 ? now - last->fetched_ms : -1);
    cJSON_AddStringToObject(up, "last_applied_command", s_diag_last_applied_ms >= 0 ? s_diag_last_applied : "none");
    diagnostics_add_age(up, "last_applied_age_s", s_diag_last_applied_ms >= 0 ? now - s_diag_last_applied_ms : -1);
    cJSON *arr = cJSON_AddArrayToObject(up, "history");
    for (int n = 1; n <= DIAG_HISTORY && (unsigned)n <= s_diag_next; n++) {
        diag_change_t *c = &s_diag_changes[(s_diag_next - n) % DIAG_HISTORY];
        cJSON *o = cJSON_CreateObject();
        cJSON_AddStringToObject(o, "command", c->command);
        cJSON_AddNumberToObject(o, "queued_uptime_s", c->queued_ms / 1000.0);
        if (c->fetched_ms >= 0) cJSON_AddNumberToObject(o, "fetch_ms", (double)(c->fetched_ms - c->queued_ms));
        else cJSON_AddNullToObject(o, "fetch_ms");
        if (c->reflected_ms >= 0) cJSON_AddNumberToObject(o, "reflected_ms", (double)(c->reflected_ms - c->queued_ms));
        else cJSON_AddNullToObject(o, "reflected_ms");
        cJSON_AddStringToObject(o, "state", c->reflected_ms >= 0 ? "reflected" :
                               c->superseded ? "superseded" : c->fetched_ms >= 0 ? "fetched" : "queued");
        cJSON_AddItemToArray(arr, o);
    }

    cJSON *ck = cJSON_AddObjectToObject(root, "Clock");
    cJSON_AddBoolToObject(ck, "clock_update_pending", s_want_clock.pending);
    diagnostics_add_age(ck, "clock_queued_age_s", s_diag_clock_queued < 0 ? -1 : now - s_diag_clock_queued);
    diagnostics_add_age(ck, "clock_fetched_age_s", s_diag_clock_fetched < 0 ? -1 : now - s_diag_clock_fetched);
    cJSON_AddStringToObject(ck, "sent_to_cp_plus", s_diag_clock_fetched >= 0 ? s_diag_clock_sent : "none");
    char cp[32] = "unknown";
    if (s_state.has_clock)
        snprintf(cp, sizeof(cp), "%02u:%02u:%02u %s", (unsigned)s_state.clock_hour,
                 (unsigned)s_state.clock_min, (unsigned)s_state.clock_sec,
                 s_state.clock_mode == 0 ? "24h" : "12h");
    cJSON_AddStringToObject(ck, "cp_plus_reported", cp);
    xSemaphoreGive(s_mtx);
    return root;
}

bool truma_lin_task_running(void)
{
    return s_lin_task_running;
}

/* Water mode a new command would build on: the wanted state while an update is
 * pending, otherwise the last 0x33. Returns false until a status has been seen
 * and nothing is pending. */
bool truma_lin_effective_water(uint8_t *mode)
{
    bool ok = false;
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    if (s_want_heater.pending && s_want_heater.seeded) {
        *mode = s_want_heater.target_temp_water_c;
        ok = true;
    } else if (s_state.has_status) {
        *mode = s_state.target_temp_water_c;
        ok = true;
    }
    xSemaphoreGive(s_mtx);
    return ok;
}

/* Fail the build if a stale sdkconfig silently kept old LIN pins. */
_Static_assert(CONFIG_TRUMA_LIN_TX_GPIO == 2, "LIN TX must be GPIO2 (sdkconfig.defaults)");
_Static_assert(CONFIG_TRUMA_LIN_RX_GPIO == 1, "LIN RX must be GPIO1 (sdkconfig.defaults)");
_Static_assert(CONFIG_TRUMA_LIN_ENABLE_GPIO == 5, "LIN enable must be GPIO5 (sdkconfig.defaults)");
_Static_assert(CONFIG_TRUMA_LIN_FAULT_GPIO == 4, "LIN fault must be GPIO4 (sdkconfig.defaults)");
