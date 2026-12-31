/*
 * Plain ESP-IDF NimBLE Central Driver for iDeal LED / ideal LED+ Fairy Lights
 *
 * Protocol based on the 8none1/idealLED documentation (MIT):
 *   - Write UUID:  d44bc439-abfd-45a2-b575-925416129600 (AES-128-ECB encrypted 16-byte cmds)
 *   - Notify UUID: d44bc439-abfd-45a2-b575-925416129601 (encrypted ACKs: DATSOK, REOK, DATCPOK)
 *   - Upload UUID: d44bc439-abfd-45a2-b575-92541612960a (unencrypted TYPE1 picture frames)
 *   - Supports both TYPE2 (TURN/SGLS/DEN/DOOD/DSTOP) and TYPE1 (LEDON/LEDOFF/COLO/LIGHT/DATS)
 *   - Classic Christmas palette: Red, Green, Blue, Gold (255,200,0), Orange (255,80,0)
 */
#include "idealled_ble.h"
#include "app_config.h"
#include "event_log.h"

#include <stdio.h>
#include <string.h>
#include <strings.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/event_groups.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"
#include "mbedtls/aes.h"

#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/util/util.h"

static const char *TAG = "idealled";

/* AES-128-ECB key from iDeal LED protocol */
static const uint8_t IDEALLED_AES_KEY[16] = {
    0x34, 0x52, 0x2A, 0x5B, 0x7A, 0x6E, 0x49, 0x2C,
    0x08, 0x09, 0x0A, 0x9D, 0x8D, 0x2A, 0x23, 0xF8,
};

/* Classic multicolor Christmas palette */
static const uint8_t XMAS_PALETTE[5][3] = {
    { 255,   0,   0 }, /* red */
    {   0, 255,   0 }, /* green */
    {   0,   0, 255 }, /* blue */
    { 255, 200,   0 }, /* warm yellow / gold */
    { 255,  80,   0 }, /* orange */
};

/* Characteristic UUIDs (128-bit little-endian for NimBLE) */
static const ble_uuid128_t UUID_WRITE = BLE_UUID128_INIT(
    0x00, 0x96, 0x12, 0x16, 0x54, 0x92, 0x75, 0xb5,
    0xa2, 0x45, 0xfd, 0xab, 0x39, 0xc4, 0x4b, 0xd4);
static const ble_uuid128_t UUID_NOTIFY = BLE_UUID128_INIT(
    0x01, 0x96, 0x12, 0x16, 0x54, 0x92, 0x75, 0xb5,
    0xa2, 0x45, 0xfd, 0xab, 0x39, 0xc4, 0x4b, 0xd4);
static const ble_uuid128_t UUID_UPLOAD = BLE_UUID128_INIT(
    0x0a, 0x96, 0x12, 0x16, 0x54, 0x92, 0x75, 0xb5,
    0xa2, 0x45, 0xfd, 0xab, 0x39, 0xc4, 0x4b, 0xd4);

#define EV_CMD_PENDING  BIT0
#define EV_DISCONNECTED BIT1
#define EV_CONNECTED    BIT2
#define EV_ACK_RX       BIT3
#define EV_RECONNECT    BIT4

static SemaphoreHandle_t s_mtx;
static EventGroupHandle_t s_ev;
static idealled_state_cb_t s_on_change;
static idealled_state_t s_state;

/* Active BLE connection state */
static volatile bool s_ble_synced;
static volatile uint16_t s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
static volatile uint16_t s_write_handle;
static volatile uint16_t s_notify_handle;
static volatile uint16_t s_upload_handle;
static volatile uint16_t s_mtu = 23;
static volatile bool s_connecting;
static volatile bool s_scanning;
static bool s_cmd_dirty;
static char s_last_ack[16];
static int64_t s_last_err_log_ms;

/* Pending candidate from scan */
static bool s_found_candidate;
static ble_addr_t s_cand_addr;
static char s_cand_name[32];
static bool s_cand_type1;
static uint16_t s_cand_led_count = 100;
static int8_t s_cand_rssi;

/* Saved last commanded state. The controller cannot report its state. */
#define LED_SAVE_MAGIC 0x4C454431u
#define LED_SAVE_DEBOUNCE_MS 2000
#define LED_SAVE_MAX_DELAY_MS 10000
typedef struct {
    uint32_t magic;
    uint8_t power_on, r, g, b, brightness_pct, christmas_mode;
    uint8_t reserved[2];
} led_saved_t;

static bool s_led_has_command;
static bool s_led_save_pending;
static int64_t s_led_first_change_ms, s_led_last_change_ms;
static SemaphoreHandle_t s_save_mtx;

static void mark_command_locked(void)
{
    int64_t now = esp_timer_get_time() / 1000;
    if (!s_led_save_pending) s_led_first_change_ms = now;
    s_led_last_change_ms = now;
    s_led_save_pending = true;
    s_led_has_command = true;
    s_cmd_dirty = true;
}

/* ---------------------------------------------------------------- helpers */

static void notify_change(void)
{
    if (!s_on_change) return;
    idealled_state_t snap;
    idealled_ble_get_state(&snap);
    s_on_change(&snap);
}

static void mac_to_str(const uint8_t val[6], char out[18])
{
    snprintf(out, 18, "%02X:%02X:%02X:%02X:%02X:%02X",
             val[5], val[4], val[3], val[2], val[1], val[0]);
}

static void aes128_ecb_crypt(bool encrypt, const uint8_t in[16], uint8_t out[16])
{
    mbedtls_aes_context ctx;
    mbedtls_aes_init(&ctx);
    if (encrypt) {
        mbedtls_aes_setkey_enc(&ctx, IDEALLED_AES_KEY, 128);
        mbedtls_aes_crypt_ecb(&ctx, MBEDTLS_AES_ENCRYPT, in, out);
    } else {
        mbedtls_aes_setkey_dec(&ctx, IDEALLED_AES_KEY, 128);
        mbedtls_aes_crypt_ecb(&ctx, MBEDTLS_AES_DECRYPT, in, out);
    }
    mbedtls_aes_free(&ctx);
}

static void build_named_pkt(uint8_t out[16], const char *name, const uint8_t *args, size_t args_len, int override_len)
{
    memset(out, 0, 16);
    size_t nlen = strlen(name);
    size_t body_len = nlen + args_len;
    out[0] = (uint8_t)(override_len >= 0 ? override_len : (int)body_len);
    if (1 + nlen <= 16) memcpy(out + 1, name, nlen);
    if (args && args_len > 0 && 1 + nlen + args_len <= 16) {
        memcpy(out + 1 + nlen, args, args_len);
    }
}

static esp_err_t write_encrypted_cmd(const uint8_t plain[16])
{
    if (s_conn_handle == BLE_HS_CONN_HANDLE_NONE || s_write_handle == 0) {
        return ESP_ERR_INVALID_STATE;
    }
    uint8_t enc[16];
    aes128_ecb_crypt(true, plain, enc);
    int rc = ble_gattc_write_no_rsp_flat(s_conn_handle, s_write_handle, enc, sizeof(enc));
    return (rc == 0) ? ESP_OK : ESP_FAIL;
}

static esp_err_t write_upload_frame(const uint8_t *frame, size_t len)
{
    if (s_conn_handle == BLE_HS_CONN_HANDLE_NONE || s_upload_handle == 0) {
        return ESP_ERR_INVALID_STATE;
    }
    int rc = ble_gattc_write_no_rsp_flat(s_conn_handle, s_upload_handle, frame, (uint16_t)len);
    return (rc == 0) ? ESP_OK : ESP_FAIL;
}

static bool wait_for_ack(const char *expected, uint32_t timeout_ms)
{
    TickType_t end = xTaskGetTickCount() + pdMS_TO_TICKS(timeout_ms);
    for (;;) {
        TickType_t now = xTaskGetTickCount();
        if (now >= end) return false;
        EventBits_t bits = xEventGroupWaitBits(s_ev, EV_ACK_RX | EV_DISCONNECTED, pdTRUE, pdFALSE, end - now);
        if (bits & EV_DISCONNECTED) return false;
        if (bits & EV_ACK_RX) {
            bool match = false;
            xSemaphoreTake(s_mtx, portMAX_DELAY);
            match = (strstr(s_last_ack, expected) != NULL);
            xSemaphoreGive(s_mtx);
            if (match) return true;
        }
    }
}

/* ---------------------------------------------------------------- light commands */

static void apply_state_to_hardware(const idealled_state_t *st)
{
    uint8_t pkt[16];
    uint8_t pct = st->brightness_pct;
    if (pct < 1) pct = 1;
    if (pct > 100) pct = 100;

    if (!st->power_on) {
        if (st->is_type1) {
            build_named_pkt(pkt, "LEDOFF", NULL, 0, 6);
        } else {
            uint8_t a = 0;
            build_named_pkt(pkt, "TURN", &a, 1, -1);
        }
        write_encrypted_cmd(pkt);
        event_log_add("LED", "Fairy lights -> OFF");
        return;
    }

    if (st->christmas_mode) {
        if (!st->is_type1) {
            /* TYPE2 classic multicolor Christmas sequence */
            uint8_t on_arg = 1, den_arg = 0, dstop_arg = 1;
            build_named_pkt(pkt, "TURN", &on_arg, 1, -1);
            write_encrypted_cmd(pkt);
            vTaskDelay(pdMS_TO_TICKS(100));

            build_named_pkt(pkt, "DEN", &den_arg, 1, -1);
            write_encrypted_cmd(pkt);
            vTaskDelay(pdMS_TO_TICKS(100));

            uint16_t count = st->led_count ? st->led_count : 100;
            if (count > 200) count = 200;
            for (uint16_t pos = 0; pos < count; pos++) {
                if (s_conn_handle == BLE_HS_CONN_HANDLE_NONE) return;
                const uint8_t *rgb = XMAS_PALETTE[pos % 5];
                uint8_t rs = (uint8_t)((rgb[0] * pct) / 100);
                uint8_t gs = (uint8_t)((rgb[1] * pct) / 100);
                uint8_t bs = (uint8_t)((rgb[2] * pct) / 100);
                uint8_t dood[9] = {
                    1, (uint8_t)((pos >> 8) & 0xFF), (uint8_t)(pos & 0xFF),
                    2, 100, rs, gs, bs, pct
                };
                build_named_pkt(pkt, "DOOD", dood, sizeof(dood), -1);
                write_encrypted_cmd(pkt);
                vTaskDelay(pdMS_TO_TICKS(15));
            }

            build_named_pkt(pkt, "DSTOP", &dstop_arg, 1, 5);
            write_encrypted_cmd(pkt);
            event_log_add("LED", "Fairy lights -> Christmas mode (TYPE2, %u bulbs, %u%%)", count, pct);
        } else {
            /* TYPE1 picture upload (20x20 default grid, GRB order) */
            const uint16_t cols = 20, rows = 20;
            const size_t data_len = (size_t)cols * rows * 3;
            uint8_t *pic = malloc(data_len);
            if (!pic) return;
            size_t p = 0;
            for (uint16_t c = 0; c < cols; c++) {
                for (uint16_t r = 0; r < rows; r++) {
                    const uint8_t *rgb = XMAS_PALETTE[r % 5];
                    pic[p++] = rgb[1]; /* G */
                    pic[p++] = rgb[0]; /* R */
                    pic[p++] = rgb[2]; /* B */
                }
            }

            build_named_pkt(pkt, "LEDON", NULL, 0, 6);
            write_encrypted_cmd(pkt);
            vTaskDelay(pdMS_TO_TICKS(100));

            uint8_t dats[3] = { 1, (uint8_t)((data_len >> 8) & 0xFF), (uint8_t)(data_len & 0xFF) };
            build_named_pkt(pkt, "DATS", dats, 3, -1);
            xEventGroupClearBits(s_ev, EV_ACK_RX);
            write_encrypted_cmd(pkt);
            wait_for_ack("DATSOK", 500);

            size_t chunk = (s_mtu >= 100) ? 96 : 18;
            uint8_t frame[98];
            uint8_t idx = 0;
            for (size_t off = 0; off < data_len; off += chunk) {
                if (s_conn_handle == BLE_HS_CONN_HANDLE_NONE) { free(pic); return; }
                size_t part = (data_len - off > chunk) ? chunk : (data_len - off);
                memset(frame, 0, chunk + 2);
                frame[0] = (uint8_t)(part + 1);
                frame[1] = idx++;
                memcpy(frame + 2, pic + off, part);
                xEventGroupClearBits(s_ev, EV_ACK_RX);
                write_upload_frame(frame, chunk + 2);
                if (!wait_for_ack("REOK", 300)) {
                    vTaskDelay(pdMS_TO_TICKS(20));
                }
            }
            free(pic);

            build_named_pkt(pkt, "DATCP", NULL, 0, -1);
            xEventGroupClearBits(s_ev, EV_ACK_RX);
            write_encrypted_cmd(pkt);
            wait_for_ack("DATCPOK", 500);

            uint8_t m = 1, sp = 50;
            build_named_pkt(pkt, "MODE", &m, 1, -1);
            write_encrypted_cmd(pkt);
            vTaskDelay(pdMS_TO_TICKS(50));
            build_named_pkt(pkt, "SPEED", &sp, 1, 6);
            write_encrypted_cmd(pkt);
            vTaskDelay(pdMS_TO_TICKS(50));
            build_named_pkt(pkt, "LIGHT", &pct, 1, -1);
            write_encrypted_cmd(pkt);
            event_log_add("LED", "Fairy lights -> Christmas mode (TYPE1, %u%%)", pct);
        }
        return;
    }

    /* Solid RGB color + brightness */
    if (!st->is_type1) {
        uint8_t on_arg = 1;
        build_named_pkt(pkt, "TURN", &on_arg, 1, -1);
        write_encrypted_cmd(pkt);
        vTaskDelay(pdMS_TO_TICKS(60));

        uint8_t t2_pct = (pct < 5) ? 5 : pct;
        uint8_t rs = (uint8_t)((st->r * t2_pct) / 100);
        uint8_t gs = (uint8_t)((st->g * t2_pct) / 100);
        uint8_t bs = (uint8_t)((st->b * t2_pct) / 100);
        uint8_t sgls[11] = { 0, 0, 100, 50, rs, gs, bs, rs, gs, bs, t2_pct };
        build_named_pkt(pkt, "SGLS", sgls, sizeof(sgls), 0x0F);
        write_encrypted_cmd(pkt);
    } else {
        build_named_pkt(pkt, "LEDON", NULL, 0, 6);
        write_encrypted_cmd(pkt);
        vTaskDelay(pdMS_TO_TICKS(60));

        /* TYPE1 COLO order: G, R, B */
        uint8_t colo[3] = { st->g, st->r, st->b };
        build_named_pkt(pkt, "COLO", colo, 3, 7);
        write_encrypted_cmd(pkt);
        vTaskDelay(pdMS_TO_TICKS(50));

        build_named_pkt(pkt, "LIGHT", &pct, 1, -1);
        write_encrypted_cmd(pkt);
    }
    event_log_add("LED", "Fairy lights -> RGB(%u,%u,%u) %u%%", st->r, st->g, st->b, pct);
}

/* ---------------------------------------------------------------- NimBLE callbacks */

static int on_disc_chr(uint16_t conn_handle, const struct ble_gatt_error *error,
                       const struct ble_gatt_chr *chr, void *arg)
{
    (void)conn_handle;
    (void)arg;
    if (error->status == 0 && chr) {
        if (ble_uuid_cmp(&chr->uuid.u, &UUID_WRITE.u) == 0) {
            s_write_handle = chr->val_handle;
        } else if (ble_uuid_cmp(&chr->uuid.u, &UUID_NOTIFY.u) == 0) {
            s_notify_handle = chr->val_handle;
        } else if (ble_uuid_cmp(&chr->uuid.u, &UUID_UPLOAD.u) == 0) {
            s_upload_handle = chr->val_handle;
        }
    } else if (error->status == BLE_HS_EDONE) {
        ESP_LOGI(TAG, "GATT disc done: write=%u notify=%u upload=%u",
                 s_write_handle, s_notify_handle, s_upload_handle);
        if (s_notify_handle != 0) {
            uint8_t cccd[2] = { 0x01, 0x00 };
            ble_gattc_write_no_rsp_flat(conn_handle, s_notify_handle + 1, cccd, sizeof(cccd));
        }
        xEventGroupSetBits(s_ev, EV_CONNECTED);
    }
    return 0;
}

static bool match_advert(const struct ble_gap_disc_desc *disc, char name_out[32],
                         bool *out_type1, uint16_t *out_led_count)
{
    name_out[0] = '\0';
    *out_type1 = false;
    *out_led_count = 100;

    struct ble_hs_adv_fields fields;
    if (ble_hs_adv_parse_fields(&fields, disc->data, disc->length_data) != 0) return false;

    if (fields.name && fields.name_len > 0) {
        size_t n = fields.name_len < 31 ? fields.name_len : 31;
        memcpy(name_out, fields.name, n);
        name_out[n] = '\0';
    }

    char mac_str[18];
    mac_to_str(disc->addr.val, mac_str);

    app_config_t cfg;
    app_config_get(&cfg);
    if (cfg.idealled_target[0]) {
        if (strcasecmp(mac_str, cfg.idealled_target) != 0 &&
            (name_out[0] == '\0' || strcasestr(name_out, cfg.idealled_target) == NULL)) {
            return false;
        }
    }

    bool name_ok = (strncasecmp(name_out, "ISP-", 4) == 0 ||
                    strncasecmp(name_out, "IDL-", 4) == 0 ||
                    strncasecmp(name_out, "ULK-", 4) == 0);
    bool mfg_ok = false;

    if (fields.mfg_data && fields.mfg_data_len >= 4) {
        uint16_t cid = (uint16_t)fields.mfg_data[0] | ((uint16_t)fields.mfg_data[1] << 8);
        const uint8_t *d = fields.mfg_data + 2;
        size_t dlen = fields.mfg_data_len - 2;
        if (cid == 0x5254 && dlen >= 3 && d[0] == 0x00 && d[1] == 0x61) {
            uint8_t dt = d[2];
            if (dt == 0x0F || (dt >= 0x12 && dt <= 0x17)) return false; /* unsupported */
            if (dt == 0x0D || dt == 0x0E || (dt >= 0x18 && dt <= 0x1C)) {
                *out_type1 = true;
                mfg_ok = true;
            } else if (dt == 0x10 || dt == 0x11) {
                *out_type1 = false;
                mfg_ok = true;
            }
            if (dlen >= 12 && d[6] >= 1) {
                uint16_t cnt = ((uint16_t)d[8] << 8) | d[9];
                if (cnt > 0 && cnt <= 500) *out_led_count = cnt;
            }
        } else if (cid == 0x05D6 && dlen >= 2 && d[0] == 'A' && d[1] == 'T') {
            *out_type1 = false;
            mfg_ok = true;
        }
    }

    return mfg_ok || name_ok;
}

static int gap_event_cb(struct ble_gap_event *event, void *arg)
{
    (void)arg;
    switch (event->type) {
        case BLE_GAP_EVENT_DISC: {
            if (s_found_candidate || s_connecting || s_conn_handle != BLE_HS_CONN_HANDLE_NONE) {
                return 0;
            }
            char nm[32];
            bool t1 = false;
            uint16_t cnt = 100;
            if (match_advert(&event->disc, nm, &t1, &cnt)) {
                s_found_candidate = true;
                s_cand_addr = event->disc.addr;
                strlcpy(s_cand_name, nm[0] ? nm : "iDeal-LED", sizeof(s_cand_name));
                s_cand_type1 = t1;
                s_cand_led_count = cnt;
                s_cand_rssi = event->disc.rssi;
                ble_gap_disc_cancel();
            }
            return 0;
        }

        case BLE_GAP_EVENT_DISC_COMPLETE:
            s_scanning = false;
            return 0;

        case BLE_GAP_EVENT_CONNECT:
            s_connecting = false;
            if (event->connect.status == 0) {
                s_conn_handle = event->connect.conn_handle;
                s_write_handle = 0;
                s_notify_handle = 0;
                s_upload_handle = 0;
                s_mtu = 23;
                xSemaphoreTake(s_mtx, portMAX_DELAY);
                s_state.connected = true;
                s_state.ready = false;
                s_state.is_type1 = s_cand_type1;
                s_state.led_count = s_cand_led_count;
                s_state.rssi = s_cand_rssi;
                strlcpy(s_state.dev_name, s_cand_name, sizeof(s_state.dev_name));
                mac_to_str(s_cand_addr.val, s_state.dev_mac);
                xSemaphoreGive(s_mtx);
                event_log_add("LED", "Connected to %s (%s, %s)",
                              s_cand_name, s_state.dev_mac, s_cand_type1 ? "TYPE1" : "TYPE2");
                ble_gattc_exchange_mtu(s_conn_handle, NULL, NULL);
                ble_gattc_disc_all_chrs(s_conn_handle, 1, 0xFFFF, on_disc_chr, NULL);
                notify_change();
            } else {
                xEventGroupSetBits(s_ev, EV_DISCONNECTED);
            }
            return 0;

        case BLE_GAP_EVENT_MTU:
            s_mtu = event->mtu.value;
            return 0;

        case BLE_GAP_EVENT_NOTIFY_RX: {
            uint8_t raw[16];
            uint16_t om_len = OS_MBUF_PKTLEN(event->notify_rx.om);
            if (om_len >= 16) {
                ble_hs_mbuf_to_flat(event->notify_rx.om, raw, 16, NULL);
                uint8_t plain[16];
                aes128_ecb_crypt(false, raw, plain);
                xSemaphoreTake(s_mtx, portMAX_DELAY);
                memcpy(s_last_ack, plain + 1, 15);
                s_last_ack[15] = '\0';
                xSemaphoreGive(s_mtx);
                xEventGroupSetBits(s_ev, EV_ACK_RX);
            }
            return 0;
        }

        case BLE_GAP_EVENT_DISCONNECT:
            s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
            s_write_handle = 0;
            s_notify_handle = 0;
            s_upload_handle = 0;
            xSemaphoreTake(s_mtx, portMAX_DELAY);
            s_state.connected = false;
            s_state.ready = false;
            xSemaphoreGive(s_mtx);
            event_log_add("LED", "Disconnected from fairy lights (reason=%d)", event->disconnect.reason);
            notify_change();
            xEventGroupSetBits(s_ev, EV_DISCONNECTED);
            return 0;

        default:
            return 0;
    }
}

static void ble_on_sync(void)
{
    uint8_t own_addr_type;
    ble_hs_id_infer_auto(0, &own_addr_type);
    s_ble_synced = true;
    ESP_LOGI(TAG, "NimBLE synced");
}

static void ble_on_reset(int reason)
{
    ESP_LOGW(TAG, "NimBLE reset reason=%d", reason);
    s_ble_synced = false;
}

static void ble_host_task(void *param)
{
    (void)param;
    nimble_port_run();
    nimble_port_freertos_deinit();
}

/* ---------------------------------------------------------------- worker task */

static void idealled_worker_task(void *arg)
{
    (void)arg;
    uint32_t backoff_ms = 3000;

    while (!s_ble_synced) {
        vTaskDelay(pdMS_TO_TICKS(200));
    }

    for (;;) {
        if (s_conn_handle == BLE_HS_CONN_HANDLE_NONE) {
            /* Scan for iDeal LED device */
            s_found_candidate = false;
            s_scanning = true;
            struct ble_gap_disc_params dp = {
                .filter_duplicates = 1,
                .passive = 0,
                .itvl = 0x50,
                .window = 0x30,
            };
            uint8_t own_addr_type = 0;
            ble_hs_id_infer_auto(0, &own_addr_type);
            int rc = ble_gap_disc(own_addr_type, 5000, &dp, gap_event_cb, NULL);
            if (rc != 0) {
                s_scanning = false;
                int64_t now = esp_timer_get_time() / 1000;
                if (now - s_last_err_log_ms > 60000) {
                    s_last_err_log_ms = now;
                    ESP_LOGW(TAG, "BLE scan start failed rc=%d", rc);
                }
            } else {
                for (int i = 0; i < 55 && s_scanning; i++) {
                    vTaskDelay(pdMS_TO_TICKS(100));
                }
            }

            if (s_found_candidate) {
                s_connecting = true;
                xEventGroupClearBits(s_ev, EV_CONNECTED | EV_DISCONNECTED);
                rc = ble_gap_connect(own_addr_type, &s_cand_addr, 10000, NULL, gap_event_cb, NULL);
                if (rc == 0) {
                    EventBits_t b = xEventGroupWaitBits(s_ev, EV_CONNECTED | EV_DISCONNECTED,
                                                        pdTRUE, pdFALSE, pdMS_TO_TICKS(12000));
                    if ((b & EV_CONNECTED) && s_write_handle != 0) {
                        backoff_ms = 3000;
                        /* 3-second post-connect settle (see 8none1/idealLED issue #36) */
                        vTaskDelay(pdMS_TO_TICKS(3000));
                        if (s_conn_handle != BLE_HS_CONN_HANDLE_NONE) {
                            xSemaphoreTake(s_mtx, portMAX_DELAY);
                            s_state.ready = true;
                            /* Re-send the restored or last commanded state so the
                             * controller matches what is reported to the Cerbo. */
                            if (s_led_has_command) s_cmd_dirty = true;
                            xSemaphoreGive(s_mtx);
                            notify_change();
                        }
                        continue;
                    }
                } else {
                    s_connecting = false;
                }
            }

            /* Backoff before next scan */
            xEventGroupWaitBits(s_ev, EV_RECONNECT, pdTRUE, pdFALSE, pdMS_TO_TICKS(backoff_ms));
            if (backoff_ms < 30000) backoff_ms = (backoff_ms * 2 > 30000) ? 30000 : backoff_ms * 2;
            continue;
        }

        /* Connected & ready: wait for a command or disconnect */
        bool do_apply = false;
        idealled_state_t snap;
        xSemaphoreTake(s_mtx, portMAX_DELAY);
        if (s_cmd_dirty && s_state.ready) {
            s_cmd_dirty = false;
            snap = s_state;
            do_apply = true;
        }
        xSemaphoreGive(s_mtx);

        if (do_apply) {
            apply_state_to_hardware(&snap);
            continue;
        }

        EventBits_t bits = xEventGroupWaitBits(s_ev, EV_CMD_PENDING | EV_DISCONNECTED | EV_RECONNECT,
                                               pdTRUE, pdFALSE, pdMS_TO_TICKS(1000));
        if (bits & EV_RECONNECT) {
            if (s_conn_handle != BLE_HS_CONN_HANDLE_NONE) {
                ble_gap_terminate(s_conn_handle, BLE_ERR_REM_USER_CONN_TERM);
            }
        }
    }
}

/* ---------------------------------------------------------------- public API */

esp_err_t idealled_ble_save(bool force)
{
    if (!s_mtx || !s_save_mtx) return ESP_ERR_INVALID_STATE;
    xSemaphoreTake(s_save_mtx, portMAX_DELAY);
    led_saved_t saved;
    memset(&saved, 0, sizeof(saved));
    bool write = false;
    int64_t change = 0;
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    int64_t now = esp_timer_get_time() / 1000;
    if (s_led_save_pending && (force ||
        now - s_led_last_change_ms >= LED_SAVE_DEBOUNCE_MS ||
        now - s_led_first_change_ms >= LED_SAVE_MAX_DELAY_MS)) {
        saved.magic = LED_SAVE_MAGIC;
        saved.power_on = s_state.power_on;
        saved.r = s_state.r;
        saved.g = s_state.g;
        saved.b = s_state.b;
        saved.brightness_pct = s_state.brightness_pct;
        saved.christmas_mode = s_state.christmas_mode;
        change = s_led_last_change_ms;
        s_led_save_pending = false;
        write = true;
    }
    xSemaphoreGive(s_mtx);

    esp_err_t err = ESP_OK;
    if (write) {
        nvs_handle_t h;
        err = nvs_open("idealled", NVS_READWRITE, &h);
        if (err == ESP_OK) {
            led_saved_t old;
            size_t len = sizeof(old);
            if (nvs_get_blob(h, "state", &old, &len) != ESP_OK || len != sizeof(old) ||
                memcmp(&old, &saved, sizeof(saved)) != 0) {
                err = nvs_set_blob(h, "state", &saved, sizeof(saved));
                if (err == ESP_OK) err = nvs_commit(h);
            }
            nvs_close(h);
        }
        if (err != ESP_OK) {
            xSemaphoreTake(s_mtx, portMAX_DELAY);
            if (!s_led_save_pending) {
                s_led_save_pending = true;
                s_led_first_change_ms = s_led_last_change_ms = now;
            }
            xSemaphoreGive(s_mtx);
            (void)change;
            event_log_add("LED", "Saving fairy light state failed: %s", esp_err_to_name(err));
        }
    }
    xSemaphoreGive(s_save_mtx);
    return err;
}

static void led_save_task(void *arg)
{
    (void)arg;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(500));
        idealled_ble_save(false);
    }
}

static void load_led_state(void)
{
    nvs_handle_t h;
    if (nvs_open("idealled", NVS_READONLY, &h) != ESP_OK) return;
    led_saved_t saved;
    size_t len = sizeof(saved);
    esp_err_t err = nvs_get_blob(h, "state", &saved, &len);
    nvs_close(h);
    if (err != ESP_OK || len != sizeof(saved) || saved.magic != LED_SAVE_MAGIC ||
        saved.power_on > 1 || saved.christmas_mode > 1 ||
        saved.brightness_pct < 1 || saved.brightness_pct > 100) return;
    s_state.power_on = saved.power_on;
    s_state.r = saved.r;
    s_state.g = saved.g;
    s_state.b = saved.b;
    s_state.brightness_pct = saved.brightness_pct;
    s_state.christmas_mode = saved.christmas_mode;
    s_led_has_command = true;
    s_cmd_dirty = true;
    event_log_add("LED", "Restored fairy light state: %s", saved.power_on ? "ON" : "OFF");
}

esp_err_t idealled_ble_start(idealled_state_cb_t on_change)
{
    s_mtx = xSemaphoreCreateMutex();
    s_ev = xEventGroupCreate();
    s_save_mtx = xSemaphoreCreateMutex();
    if (!s_mtx || !s_ev || !s_save_mtx) return ESP_ERR_NO_MEM;
    s_on_change = on_change;

    memset(&s_state, 0, sizeof(s_state));
    s_state.r = 255;
    s_state.g = 200;
    s_state.b = 120;
    s_state.brightness_pct = 40; /* dim warm white: 80% near-white sags along the USB-powered string */
    s_state.led_count = 100;
    load_led_state();

    esp_err_t err = nimble_port_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nimble_port_init failed: %s", esp_err_to_name(err));
        return err;
    }

    ble_hs_cfg.sync_cb = ble_on_sync;
    ble_hs_cfg.reset_cb = ble_on_reset;
    nimble_port_freertos_init(ble_host_task);

    xTaskCreate(idealled_worker_task, "idealled", 4096, NULL, 5, NULL);
    if (xTaskCreate(led_save_task, "led_save", 3072, NULL, 2, NULL) != pdPASS) return ESP_ERR_NO_MEM;
    event_log_add("LED", "iDeal LED NimBLE controller started");
    return ESP_OK;
}

void idealled_ble_get_state(idealled_state_t *out)
{
    if (!out) return;
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    *out = s_state;
    xSemaphoreGive(s_mtx);
}

esp_err_t idealled_ble_set_power(bool on)
{
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    s_state.power_on = on;
    mark_command_locked();
    xSemaphoreGive(s_mtx);
    xEventGroupSetBits(s_ev, EV_CMD_PENDING);
    notify_change();
    return ESP_OK;
}

esp_err_t idealled_ble_set_rgb(uint8_t r, uint8_t g, uint8_t b, uint8_t brightness_pct)
{
    if (brightness_pct < 1) brightness_pct = 1;
    if (brightness_pct > 100) brightness_pct = 100;
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    s_state.power_on = true;
    s_state.r = r;
    s_state.g = g;
    s_state.b = b;
    s_state.brightness_pct = brightness_pct;
    s_state.christmas_mode = false; /* Picking solid RGB exits Christmas mode */
    mark_command_locked();
    xSemaphoreGive(s_mtx);
    xEventGroupSetBits(s_ev, EV_CMD_PENDING);
    notify_change();
    return ESP_OK;
}

esp_err_t idealled_ble_set_christmas_mode(bool on)
{
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    if (on) {
        /* Christmas on also powers the lights on. */
        s_state.power_on = true;
        s_state.christmas_mode = true;
    } else {
        /* Christmas off drops to the solid color but keeps the current power state. */
        s_state.christmas_mode = false;
    }
    mark_command_locked();
    xSemaphoreGive(s_mtx);
    xEventGroupSetBits(s_ev, EV_CMD_PENDING);
    notify_change();
    return ESP_OK;
}

void idealled_ble_reconnect(void)
{
    if (s_ev) xEventGroupSetBits(s_ev, EV_RECONNECT);
}

bool idealled_ble_read_rssi(int8_t *rssi)
{
    idealled_state_t st;
    idealled_ble_get_state(&st);
    if (!st.connected) return false;
    return ble_gap_conn_rssi(s_conn_handle, rssi) == 0;
}
