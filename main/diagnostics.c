#include "build_version.h"
/* Read-only diagnostics web page. */
#include "diagnostics.h"
#include "crash_log.h"
#include "truma_lin.h"
#include "app_config.h"
#include "storage_sleep.h"
#include "sdkconfig.h"
#if CONFIG_BRIDGE_ENABLE_IDEALLED
#include "idealled_ble.h"
#endif

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "esp_heap_caps.h"
#include "esp_app_desc.h"
#include "esp_ota_ops.h"

static portMUX_TYPE s_time_mux = portMUX_INITIALIZER_UNLOCKED;
static char s_time_source[32] = "none";
static int64_t s_time_sync_ms = -1;
static time_t s_time_sync_epoch;

static int64_t now_ms(void) { return esp_timer_get_time() / 1000; }

void diagnostics_add_age(cJSON *o, const char *key, long long ms)
{
    if (ms < 0) cJSON_AddNullToObject(o, key);
    else cJSON_AddNumberToObject(o, key, (double)ms / 1000.0);
}

void diagnostics_time_synced(const char *source)
{
    portENTER_CRITICAL(&s_time_mux);
    strlcpy(s_time_source, source, sizeof(s_time_source));
    s_time_sync_ms = now_ms();
    s_time_sync_epoch = time(NULL);
    portEXIT_CRITICAL(&s_time_mux);
}

static const char *reset_name(esp_reset_reason_t r)
{
    switch (r) {
    case ESP_RST_POWERON: return "power on";
    case ESP_RST_EXT: return "external reset";
    case ESP_RST_SW: return "software reset";
    case ESP_RST_PANIC: return "panic";
    case ESP_RST_INT_WDT: return "interrupt watchdog";
    case ESP_RST_TASK_WDT: return "task watchdog";
    case ESP_RST_WDT: return "watchdog";
    case ESP_RST_DEEPSLEEP: return "deep sleep";
    case ESP_RST_BROWNOUT: return "brownout";
    case ESP_RST_USB: return "USB reset";
    case ESP_RST_JTAG: return "JTAG reset";
    default: return "other";
    }
}

static const char DIAG_HTML[] = "<!DOCTYPE html><html lang='en'><head><meta charset='utf-8'>\n<meta name='viewport' content='width=device-width,initial-scale=1'><title>Truma Diagnostics</title>\n<style>body{font-family:system-ui,sans-serif;background:#111827;color:#f3f4f6;padding:12px;max-width:760px;margin:auto}\na{color:#93c5fd}h1{font-size:1.3rem}h2{font-size:1rem;color:#93c5fd;margin:16px 0 6px}\n.card{background:#1f2937;border-radius:10px;padding:8px 10px;overflow-x:auto}\ntable{width:100%;border-collapse:collapse;font-size:.85rem}td,th{padding:5px 4px;border-bottom:1px solid #374151;text-align:left;vertical-align:top;overflow-wrap:anywhere}\ntd:first-child{color:#9ca3af}th{color:#9ca3af}.err{color:#fca5a5}</style></head><body>\n<h1>Truma Diagnostics</h1><a href='/'>Back to controls</a><div id='err' class='err'></div><main id='main'>Loading...</main>\n<script>\nfunction fmt(k,v){\n if(v===null||v===undefined)return '--';\n if(typeof v==='boolean')return v?'yes':'no';\n if(Array.isArray(v))return v.length?v.join(', '):'none';\n if(k.endsWith('_age_s'))return Number(v).toFixed(1)+' s';\n return String(v);\n}\nfunction row(t,cells,header){\n const tr=document.createElement('tr');\n for(const c of cells){const e=document.createElement(header?'th':'td');e.textContent=c;tr.appendChild(e);}\n t.appendChild(tr);\n}\nasync function load(){\n try{\n  const r=await fetch('/api/diag',{cache:'no-store'});if(!r.ok)throw new Error('HTTP '+r.status);\n  const d=await r.json(),m=document.getElementById('main');m.textContent='';\n  for(const [name,sec] of Object.entries(d)){\n   const h=document.createElement('h2');h.textContent=name;m.appendChild(h);\n   const card=document.createElement('div');card.className='card';m.appendChild(card);\n   const t=document.createElement('table');card.appendChild(t);\n   for(const [k,v] of Object.entries(sec)){\n    if(k==='history'){\n     const ht=document.createElement('table');card.appendChild(ht);\n     row(ht,['Command','Queued (uptime s)','Fetched after ms','Status 0x33 after ms','State'],true);\n     if(!v.length)row(ht,['No commands since boot','','','',''],false);\n     for(const x of v)row(ht,[x.command,fmt('',x.queued_uptime_s),fmt('',x.fetch_ms),fmt('',x.reflected_ms),x.state],false);\n    }else row(t,[k.replace(/_/g,' '),fmt(k,v)],false);\n   }\n  }\n  document.getElementById('err').textContent='';\n }catch(e){document.getElementById('err').textContent='Refresh failed: '+e.message;}\n}\nload();setInterval(load,2000);\n</script></body></html>";

static esp_err_t page(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_sendstr(req, DIAG_HTML);
}

static esp_err_t api(httpd_req_t *req)
{
    cJSON *root = truma_lin_diagnostics();
    if (!root) return httpd_resp_send_500(req);

    cJSON *ck = cJSON_GetObjectItemCaseSensitive(root, "Clock");
    char source[32], t1[48] = "never", t2[48] = "not set";
    int64_t sync_ms;
    time_t epoch;
    portENTER_CRITICAL(&s_time_mux);
    memcpy(source, s_time_source, sizeof(source));
    sync_ms = s_time_sync_ms;
    epoch = s_time_sync_epoch;
    portEXIT_CRITICAL(&s_time_mux);
    struct tm lt;
    time_t now = time(NULL);
    if (sync_ms >= 0 && localtime_r(&epoch, &lt)) strftime(t1, sizeof(t1), "%Y-%m-%d %H:%M:%S %Z", &lt);
    if (now > 1700000000 && localtime_r(&now, &lt)) strftime(t2, sizeof(t2), "%Y-%m-%d %H:%M:%S %Z", &lt);
#if CONFIG_BRIDGE_NET_WIFI
    if (sync_ms < 0 && now > 1700000000) strlcpy(source, "SNTP", sizeof(source));
#endif
    cJSON_AddStringToObject(ck, "time_source", source);
    cJSON_AddStringToObject(ck, "last_sync", t1);
    cJSON_AddStringToObject(ck, "bridge_time", t2);

    cJSON_AddItemToObject(root, "USB NIC and Shelly", shelly_rpc_diagnostics());

    cJSON *ble = cJSON_AddObjectToObject(root, "BLE");
#if CONFIG_BRIDGE_ENABLE_IDEALLED
    idealled_state_t led;
    memset(&led, 0, sizeof(led));
    idealled_ble_get_state(&led);
    cJSON_AddBoolToObject(ble, "connected", led.connected);
    cJSON_AddBoolToObject(ble, "ready", led.ready);
    cJSON_AddStringToObject(ble, "name", led.dev_name);
    cJSON_AddStringToObject(ble, "mac", led.dev_mac);
    char rssi[48];
    int8_t current = 0;
    if (led.connected && idealled_ble_read_rssi(&current)) {
        snprintf(rssi, sizeof(rssi), "%d dBm", (int)current);
        cJSON_AddStringToObject(ble, "rssi", rssi);
    } else if (led.rssi) {
        snprintf(rssi, sizeof(rssi), "%d dBm (scan)", (int)led.rssi);
        cJSON_AddStringToObject(ble, "rssi", rssi);
    } else {
        cJSON_AddNullToObject(ble, "rssi");
    }
#else
    cJSON_AddStringToObject(ble, "status", "disabled");
#endif

    cJSON *sys = cJSON_AddObjectToObject(root, "System");
    cJSON_AddNumberToObject(sys, "uptime_s", (double)(now_ms() / 1000));
    cJSON_AddNumberToObject(sys, "free_heap_bytes", esp_get_free_heap_size());
    cJSON_AddNumberToObject(sys, "min_free_heap_bytes", esp_get_minimum_free_heap_size());
    cJSON_AddStringToObject(sys, "reset_reason", reset_name(esp_reset_reason()));
    const esp_app_desc_t *app = esp_app_get_description();
    cJSON_AddStringToObject(sys, "firmware", app->version);
    cJSON_AddStringToObject(sys, "commit", DIAG_GIT_COMMIT);
    char built[64];
    snprintf(built, sizeof(built), "%s %s", app->date, app->time);
    cJSON_AddStringToObject(sys, "built", built);
    const esp_partition_t *running = esp_ota_get_running_partition();
    const esp_partition_t *boot = esp_ota_get_boot_partition();
    cJSON_AddStringToObject(sys, "ota_running_partition", running ? running->label : "unknown");
    cJSON_AddStringToObject(sys, "ota_boot_partition", boot ? boot->label : "unknown");

    cJSON *stacks = cJSON_AddObjectToObject(root, "Task stacks (minimum free bytes)");
    static const struct {
        const char *name;
        unsigned size;
    } task_list[] = {
        {"status_clk", 6144},
        {"truma_lin", 4096},
        {"notifications", 6144},
        {"shelly_notify", 4096},
        {"storage_sleep", 4096},
#if CONFIG_BRIDGE_NET_USB_NIC
        {"usb_nic", 3072},
#endif
#if CONFIG_BRIDGE_NET_WIFI
        {"wifi_mgr", 4096},
#endif
#if CONFIG_BRIDGE_ENABLE_IDEALLED
        {"idealled", 4096},
        {"led_save", 3072},
        {"nimble_host", CONFIG_BT_NIMBLE_HOST_TASK_STACK_SIZE},
#endif
        {"httpd", 8192},
        {"tiT", CONFIG_LWIP_TCPIP_TASK_STACK_SIZE},
    };
    for (size_t i = 0; i < sizeof(task_list) / sizeof(task_list[0]); i++) {
        TaskHandle_t h = xTaskGetHandle(task_list[i].name);
        if (!h) continue;
        unsigned free_min = (unsigned)uxTaskGetStackHighWaterMark(h) * sizeof(StackType_t);
        char value[80];
        snprintf(value, sizeof(value), "%u free of %u (peak used %u)", free_min, task_list[i].size,
                 task_list[i].size > free_min ? task_list[i].size - free_min : 0);
        cJSON_AddStringToObject(stacks, task_list[i].name, value);
    }

    cJSON *slp = cJSON_AddObjectToObject(root, "Storage sleep");
    storage_sleep_add_json(slp);

    cJSON_AddItemToObject(root, "Last crash", crash_log_json());

    char *txt = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!txt) return httpd_resp_send_500(req);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    esp_err_t e = httpd_resp_sendstr(req, txt);
    free(txt);
    return e;
}

esp_err_t diagnostics_init(httpd_handle_t server)
{
    static const httpd_uri_t a = { .uri = "/diag", .method = HTTP_GET, .handler = page };
    static const httpd_uri_t b = { .uri = "/api/diag", .method = HTTP_GET, .handler = api };
    esp_err_t e = httpd_register_uri_handler(server, &a);
    if (e != ESP_OK) return e;
    return httpd_register_uri_handler(server, &b);
}
