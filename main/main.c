#include "diagnostics.h"
#include "crash_log.h"
#include <stdio.h>
#include <time.h>
#include <string.h>
#include <stdlib.h>
#include <fcntl.h>
#include <errno.h>
#include <sys/time.h>
#include "lwip/sockets.h"
#include "lwip/netdb.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "esp_log.h"
#include "esp_http_server.h"
#include "esp_ota_ops.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "sdkconfig.h"

#include "board_hw.h"
#include "event_log.h"
#include "app_config.h"
#include "storage_sleep.h"
#include "notifications.h"
#include "net_mgr.h"
#include "truma_lin.h"
#include "shelly_rpc.h"
#include "web_ui.h"
#if CONFIG_BRIDGE_ENABLE_IDEALLED
#include "idealled_ble.h"
#endif

static const char *TAG = "main";

static void on_truma_state_change(const truma_state_t *st)
{
    shelly_rpc_notify_state(st);
}

#if CONFIG_BRIDGE_ENABLE_IDEALLED
static void on_idealled_state_change(const idealled_state_t *led)
{
    (void)led;
    shelly_rpc_notify_all();
}
#endif

#if CONFIG_BRIDGE_NET_USB_NIC
/* The USB link has no gateway or DNS, so SNTP can't reach the internet. The Cerbo
 * (DHCP client at 172.26.26.2) serves HTTP with a Date header in GMT; use that. */
#define CERBO_USB_IP "172.26.26.2"

static int remaining_ms(int64_t deadline)
{
    int64_t left = (deadline - esp_timer_get_time()) / 1000;
    return left > 0 ? (int)left : 0;
}

static bool wait_socket(int fd, bool writing, int64_t deadline)
{
    for (;;) {
        int left = remaining_ms(deadline);
        if (left <= 0) return false;
        fd_set set;
        FD_ZERO(&set);
        FD_SET(fd, &set);
        struct timeval tv = { .tv_sec = left / 1000, .tv_usec = (left % 1000) * 1000 };
        int rc = select(fd + 1, writing ? NULL : &set, writing ? &set : NULL, NULL, &tv);
        if (rc < 0 && errno == EINTR) continue;
        return rc > 0;
    }
}

__attribute__((noinline)) static bool fetch_cerbo_http_time_buf(time_t *out, char *buf, size_t buf_size)
{
    int fd = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (fd < 0) return false;
    /* One deadline covers connect, send and receive. A rebooting Cerbo must not
     * stop this task from feeding the watchdog. */
    int64_t deadline = esp_timer_get_time() + 3000000LL;
    struct sockaddr_in dst = { .sin_family = AF_INET, .sin_port = htons(80) };
    inet_pton(AF_INET, CERBO_USB_IP, &dst.sin_addr);
    bool ok = false;
    int flags = fcntl(fd, F_GETFL, 0);
    if (flags < 0 || fcntl(fd, F_SETFL, flags | O_NONBLOCK) < 0) {
        close(fd);
        return false;
    }
    bool connected = connect(fd, (struct sockaddr *)&dst, sizeof(dst)) == 0;
    if (!connected && (errno == EINPROGRESS || errno == EWOULDBLOCK || errno == EALREADY) &&
        wait_socket(fd, true, deadline)) {
        int err = 0;
        socklen_t len = sizeof(err);
        connected = getsockopt(fd, SOL_SOCKET, SO_ERROR, &err, &len) == 0 && err == 0;
    }
    if (connected) {
        static const char req[] = "HEAD / HTTP/1.0\r\nHost: " CERBO_USB_IP "\r\nConnection: close\r\n\r\n";
        bool sent = wait_socket(fd, true, deadline) &&
                    send(fd, req, sizeof(req) - 1, MSG_DONTWAIT) == (int)sizeof(req) - 1;
        if (sent) {
            int total = 0;
            while (total < (int)buf_size - 1 && wait_socket(fd, false, deadline)) {
                int n = recv(fd, buf + total, buf_size - 1 - total, MSG_DONTWAIT);
                if (n < 0 && (errno == EWOULDBLOCK || errno == EAGAIN || errno == EINTR)) continue;
                if (n <= 0) break;
                total += n;
                buf[total] = '\0';
                if (strstr(buf, "\r\n\r\n")) break;
            }
            buf[total] = '\0';
            char *d = strstr(buf, "\r\nDate: ");
            if (d) {
                struct tm g;
                memset(&g, 0, sizeof(g));
                if (strptime(d + 8, "%a, %d %b %Y %H:%M:%S", &g) != NULL) {
                    /* Header is GMT: parse as UTC, then restore the configured TZ. */
                    setenv("TZ", "UTC0", 1);
                    tzset();
                    time_t t = mktime(&g);
                    app_config_t tzcfg;
                    app_config_get(&tzcfg);
                    setenv("TZ", tzcfg.tz_posix, 1);
                    tzset();
                    if (t > 1700000000) {
                        *out = t;
                        ok = true;
                    }
                }
            }
        }
    }
    close(fd);
    return ok;
}

static bool fetch_cerbo_http_time(time_t *out)
{
    /* Keep the 1 KB response buffer off the task stack. */
    const size_t size = 1024;
    char *buf = calloc(1, size);
    if (!buf) return false;
    bool ok = fetch_cerbo_http_time_buf(out, buf, size);
    free(buf);
    return ok;
}
#endif

static void status_and_clock_task(void *arg)
{
    (void)arg;
    bool blink = false;
    time_t last_clk_sync = 0;

    esp_task_wdt_add(NULL);
    for (;;) {
        esp_task_wdt_reset();
        blink = !blink;
        truma_state_t st;
        truma_lin_get_state(&st);
        bool net_up = net_mgr_is_connected();

        if (st.error_code != 0) {
            board_hw_set_led_rgb(blink ? 24 : 0, 0, 0);
        } else if (net_up && st.lin_alive && st.cp_plus_registered) {
            board_hw_set_led_rgb(0, 12, 0);
        } else if (net_up) {
            board_hw_set_led_rgb(0, 0, blink ? 16 : 0);
        } else {
            board_hw_set_led_rgb(blink ? 16 : 0, blink ? 8 : 0, 0);
        }

        app_config_t cfg;
        app_config_get(&cfg);
#if CONFIG_BRIDGE_NET_USB_NIC
        /* Refresh the system clock from the Cerbo at boot and every 6 h. */
        static int64_t last_time_fetch_ms = -1;
        static bool time_valid = false;
        int64_t ms_now = esp_timer_get_time() / 1000;
        if (net_up && (last_time_fetch_ms < 0 ||
                       ms_now - last_time_fetch_ms >= (time_valid ? 6LL * 3600 * 1000 : 15000))) {
            last_time_fetch_ms = ms_now;
            time_t t;
            bool fetched = fetch_cerbo_http_time(&t);
            esp_task_wdt_reset();
            if (fetched) {
                struct timeval stv = { .tv_sec = t, .tv_usec = 0 };
                settimeofday(&stv, NULL);
                diagnostics_time_synced("Cerbo HTTP Date");
                if (!time_valid) {
                    struct tm lt0;
                    localtime_r(&t, &lt0);
                    event_log_add("CLK", "Time set from Cerbo HTTP Date: %02d:%02d:%02d local", lt0.tm_hour, lt0.tm_min, lt0.tm_sec);
                    last_clk_sync = 0; /* push the fresh time to the CP Plus */
                }
                time_valid = true;
            }
        }
#endif
        time_t now = time(NULL);
        if (cfg.clock_sync_enable && st.lin_alive && st.cp_plus_registered &&
            now > 1700000000 && (last_clk_sync == 0 || (now - last_clk_sync) >= 86400)) {
            struct tm lt;
            localtime_r(&now, &lt);
            truma_lin_set_clock((uint8_t)lt.tm_hour, (uint8_t)lt.tm_min, (uint8_t)lt.tm_sec);
            last_clk_sync = now;
        }

        esp_task_wdt_reset();

        static bool marked_valid = false;
        if (!marked_valid && net_up && truma_lin_task_running()) {
            esp_err_t mv = esp_ota_mark_app_valid_cancel_rollback();
            marked_valid = true;
            event_log_add("SYS", "App marked valid (%s)", esp_err_to_name(mv));
        }

        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    esp_task_wdt_config_t wdt = {
        .timeout_ms = 10000,
        .idle_core_mask = (1 << 0) | (1 << 1),
        .trigger_panic = true,
    };
    esp_err_t werr = esp_task_wdt_reconfigure(&wdt);
    if (werr == ESP_ERR_INVALID_STATE) werr = esp_task_wdt_init(&wdt);
    if (werr != ESP_OK) ESP_LOGW(TAG, "task watchdog config: %s", esp_err_to_name(werr));

    event_log_init();
    crash_log_init();
    storage_sleep_boot_init();
    board_hw_init();
    app_config_init();
    notifications_init();

    event_log_add("SYS", "Truma-Victron Bridge starting (%s)", board_hw_name());

    ESP_ERROR_CHECK(net_mgr_start());

    httpd_config_t hcfg = HTTPD_DEFAULT_CONFIG();
    hcfg.max_uri_handlers = 32;
    hcfg.uri_match_fn = httpd_uri_match_wildcard;
    hcfg.stack_size = 8192;
    hcfg.lru_purge_enable = true;

    httpd_handle_t server = NULL;
    ESP_ERROR_CHECK(httpd_start(&server, &hcfg));

    ESP_ERROR_CHECK(shelly_rpc_init(server));
    ESP_ERROR_CHECK(web_ui_init(server));
    ESP_ERROR_CHECK(truma_lin_start(on_truma_state_change));
#if CONFIG_BRIDGE_ENABLE_IDEALLED
    ESP_ERROR_CHECK(idealled_ble_start(on_idealled_state_change));
#endif

    xTaskCreate(status_and_clock_task, "status_clk", 6144, NULL, 2, NULL);
    notifications_start();
    storage_sleep_start();
    ESP_LOGI(TAG, "Bridge startup complete.");
}
