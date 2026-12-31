#include "build_version.h"
/* Keep the last crash without changing the flash partition table (OTA-safe).
 * The panic handler writes RTC memory only; the next boot copies it to NVS. */
#include "crash_log.h"
#include "event_log.h"

#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_attr.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_debug_helpers.h"
#include "esp_cpu.h"
#include "esp_cpu_utils.h"
#include <stddef.h>
#include "esp_memory_utils.h"
#include "esp_private/panic_internal.h"
#include "xtensa_context.h"
#include "nvs.h"

#define CRASH_MAGIC 0x43525331u
#define CRASH_FRAMES 16

typedef struct {
    uint32_t magic;
    uint32_t count;
    uint32_t core;
    uint32_t pc;
    uint32_t uptime_s;
    uint32_t depth;
    uint32_t bt[CRASH_FRAMES];
    char reason[128];
    char details[160];
    char task[20];
    char commit[48];
    uint32_t checksum;
} crash_t;

static RTC_NOINIT_ATTR crash_t s_rtc;
static crash_t s_last;
static bool s_have_last;
static SemaphoreHandle_t s_mtx;

void __real_esp_panic_handler(panic_info_t *info);

static uint32_t IRAM_ATTR crc_of(const crash_t *c)
{
    const uint8_t *p = (const uint8_t *)c;
    uint32_t h = 2166136261u;
    for (size_t i = 0; i < offsetof(crash_t, checksum); i++) {
        h ^= p[i];
        h *= 16777619u;
    }
    return h;
}

static void IRAM_ATTR copy_text(char *dst, size_t n, const char *src)
{
    size_t i = 0;
    if (src && (((uintptr_t)src >= 0x3C000000u && (uintptr_t)src < 0x3E000000u) ||
                ((uintptr_t)src >= 0x3FC00000u && (uintptr_t)src < 0x3FD00000u) ||
                ((uintptr_t)src >= 0x50000000u && (uintptr_t)src < 0x50002000u))) {
        while (i + 1 < n && src[i]) {
            unsigned char c = (unsigned char)src[i];
            dst[i] = (c >= 32 && c < 127) ? (char)c : ' ';
            i++;
        }
    }
    dst[i] = 0;
}

/* Cache may be disabled during a panic; keep the build id in internal RAM. */
static DRAM_ATTR char s_commit[48] = DIAG_GIT_COMMIT;

void IRAM_ATTR __wrap_esp_panic_handler(panic_info_t *info)
{
    static DRAM_ATTR bool entered;
    if (!entered && info) {
        entered = true;
        s_rtc.magic = 0;
        s_rtc.core = (uint32_t)info->core;
        s_rtc.pc = (uint32_t)info->addr;
        s_rtc.uptime_s = 0;
        s_rtc.depth = 0;
        s_rtc.details[0] = 0;
        s_rtc.task[0] = 0;

        if (g_panic_abort) {
            copy_text(s_rtc.reason, sizeof(s_rtc.reason), "abort");
            copy_text(s_rtc.details, sizeof(s_rtc.details), g_panic_abort_details);
        } else if (info->reason) {
            copy_text(s_rtc.reason, sizeof(s_rtc.reason), info->reason);
            copy_text(s_rtc.details, sizeof(s_rtc.details), info->description);
        } else {
            copy_text(s_rtc.reason, sizeof(s_rtc.reason), info->description ? info->description : "unknown panic");
        }

        if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) {
            copy_text(s_rtc.task, sizeof(s_rtc.task), pcTaskGetName(NULL));
        }
        copy_text(s_rtc.commit, sizeof(s_rtc.commit), s_commit);

        if (info->frame) {
            const XtExcFrame *f = (const XtExcFrame *)info->frame;
            esp_backtrace_frame_t fr = {
                .pc = (uint32_t)f->pc,
                .sp = (uint32_t)f->a1,
                .next_pc = (uint32_t)f->a0,
                .exc_frame = f,
            };
            if (!s_rtc.pc) s_rtc.pc = fr.pc;
            s_rtc.bt[s_rtc.depth++] = esp_cpu_process_stack_pc(fr.pc);
            while (s_rtc.depth < CRASH_FRAMES && fr.next_pc &&
                   esp_stack_ptr_is_sane(fr.sp)) {
                if (!esp_backtrace_get_next_frame(&fr)) break;
                s_rtc.bt[s_rtc.depth++] = esp_cpu_process_stack_pc(fr.pc);
            }
        }
        s_rtc.uptime_s = (uint32_t)(esp_timer_get_time() / 1000000);
        if (info->exception == PANIC_EXCEPTION_TWDT)
            copy_text(s_rtc.reason, sizeof(s_rtc.reason), "task watchdog");
        s_rtc.magic = CRASH_MAGIC;
        s_rtc.checksum = crc_of(&s_rtc);
    }
    __real_esp_panic_handler(info);
}

void crash_log_init(void)
{
    s_mtx = xSemaphoreCreateMutex();
    nvs_handle_t h;
    bool nvs_ok = nvs_open("crashlog", NVS_READWRITE, &h) == ESP_OK;
    if (nvs_ok) {
        size_t len = sizeof(s_last);
        if (nvs_get_blob(h, "last", &s_last, &len) == ESP_OK && len == sizeof(s_last) &&
            s_last.magic == CRASH_MAGIC && s_last.checksum == crc_of(&s_last)) {
            s_have_last = true;
        }
    }

    esp_reset_reason_t rr = esp_reset_reason();
    bool crashed = rr == ESP_RST_PANIC || rr == ESP_RST_INT_WDT ||
                   rr == ESP_RST_TASK_WDT || rr == ESP_RST_WDT;
    bool changed = false;
    if (rr != ESP_RST_POWERON && s_rtc.magic == CRASH_MAGIC &&
        s_rtc.checksum == crc_of(&s_rtc)) {
        uint32_t count = s_have_last ? s_last.count : 0;
        memcpy(&s_last, &s_rtc, sizeof(s_last));
        s_last.count = count + 1;
        changed = true;
    } else if (crashed) {
        uint32_t count = s_have_last ? s_last.count : 0;
        memset(&s_last, 0, sizeof(s_last));
        s_last.magic = CRASH_MAGIC;
        s_last.count = count + 1;
        strlcpy(s_last.reason, "reset without captured panic details", sizeof(s_last.reason));
        snprintf(s_last.details, sizeof(s_last.details), "reset reason %d", (int)rr);
        strlcpy(s_last.commit, s_commit, sizeof(s_last.commit));
        changed = true;
    }
    if (changed) {
        if (rr == ESP_RST_TASK_WDT) strlcpy(s_last.reason, "task watchdog", sizeof(s_last.reason));
        else if (rr == ESP_RST_INT_WDT) strlcpy(s_last.reason, "interrupt watchdog", sizeof(s_last.reason));
        s_last.checksum = crc_of(&s_last);
        s_have_last = true;
        if (nvs_ok) {
            esp_err_t err = nvs_set_blob(h, "last", &s_last, sizeof(s_last));
            if (err == ESP_OK) err = nvs_commit(h);
            if (err != ESP_OK) event_log_add("SYS", "Saving crash log failed: %s", esp_err_to_name(err));
        }
    }
    s_rtc.magic = 0;
    if (nvs_ok) nvs_close(h);
    if (changed) event_log_add("SYS", "Previous run crashed: %.80s PC=0x%08x",
                               s_last.reason, (unsigned)s_last.pc);
}

cJSON *crash_log_json(void)
{
    cJSON *o = cJSON_CreateObject();
    if (!o) return NULL;
    if (s_mtx) xSemaphoreTake(s_mtx, portMAX_DELAY);
    cJSON_AddBoolToObject(o, "recorded", s_have_last);
    if (s_have_last) {
        char buf[16];
        cJSON_AddNumberToObject(o, "count", s_last.count);
        cJSON_AddStringToObject(o, "reason", s_last.reason);
        cJSON_AddStringToObject(o, "details", s_last.details);
        cJSON_AddStringToObject(o, "task", s_last.task);
        snprintf(buf, sizeof(buf), "0x%08x", (unsigned)s_last.pc);
        cJSON_AddStringToObject(o, "pc", buf);
        cJSON_AddNumberToObject(o, "core", s_last.core);
        cJSON_AddNumberToObject(o, "uptime_s", s_last.uptime_s);
        cJSON_AddStringToObject(o, "commit", s_last.commit);
        cJSON *bt = cJSON_AddArrayToObject(o, "backtrace");
        for (uint32_t i = 0; i < s_last.depth && i < CRASH_FRAMES; i++) {
            snprintf(buf, sizeof(buf), "0x%08x", (unsigned)s_last.bt[i]);
            cJSON_AddItemToArray(bt, cJSON_CreateString(buf));
        }
    }
    if (s_mtx) xSemaphoreGive(s_mtx);
    return o;
}
