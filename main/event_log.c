#include "event_log.h"

#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include "esp_log.h"

#define LOG_RING_CAP 64
#define LOG_LINE_MAX 128

typedef struct {
    int64_t up_ms;
    char tag[10];
    char msg[LOG_LINE_MAX];
} log_entry_t;

static log_entry_t s_ring[LOG_RING_CAP];
static size_t s_head;
static size_t s_count;
static SemaphoreHandle_t s_mtx;

void event_log_init(void)
{
    if (!s_mtx) s_mtx = xSemaphoreCreateMutex();
}

void event_log_add(const char *tag, const char *fmt, ...)
{
    char buf[LOG_LINE_MAX];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);

    ESP_LOGI(tag ? tag : "ev", "%s", buf);

    if (!s_mtx) return;
    if (xSemaphoreTake(s_mtx, pdMS_TO_TICKS(50)) != pdTRUE) return;

    log_entry_t *e = &s_ring[s_head];
    e->up_ms = esp_timer_get_time() / 1000;
    strlcpy(e->tag, tag ? tag : "SYS", sizeof(e->tag));
    strlcpy(e->msg, buf, sizeof(e->msg));

    s_head = (s_head + 1) % LOG_RING_CAP;
    if (s_count < LOG_RING_CAP) s_count++;

    xSemaphoreGive(s_mtx);
}

static size_t append_json_escaped(char *out, size_t max_len, size_t pos, const char *s)
{
    for (; *s && pos + 2 < max_len; s++) {
        unsigned char c = (unsigned char)*s;
        if (c == '"' || c == '\\') {
            if (pos + 3 >= max_len) break;
            out[pos++] = '\\';
            out[pos++] = (char)c;
        } else if (c >= 0x20) {
            out[pos++] = (char)c;
        }
    }
    return pos;
}

size_t event_log_dump_json(char *out, size_t out_size)
{
    if (!out || out_size < 4) return 0;
    size_t pos = 0;
    out[pos++] = '[';

    if (s_mtx && xSemaphoreTake(s_mtx, pdMS_TO_TICKS(100)) == pdTRUE) {
        size_t start = (s_count < LOG_RING_CAP) ? 0 : s_head;
        for (size_t i = 0; i < s_count; i++) {
            const log_entry_t *e = &s_ring[(start + i) % LOG_RING_CAP];
            char hdr[48];
            int hlen = snprintf(hdr, sizeof(hdr), "%s{\"ms\":%lld,\"t\":\"%s\",\"m\":\"",
                                (i > 0) ? "," : "", (long long)e->up_ms, e->tag);
            if (hlen < 0 || pos + (size_t)hlen + 8 >= out_size) break;
            memcpy(out + pos, hdr, (size_t)hlen);
            pos += (size_t)hlen;
            pos = append_json_escaped(out, out_size - 4, pos, e->msg);
            if (pos + 3 >= out_size) break;
            out[pos++] = '"';
            out[pos++] = '}';
        }
        xSemaphoreGive(s_mtx);
    }

    out[pos++] = ']';
    out[pos] = '\0';
    return pos;
}
