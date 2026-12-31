#include "board_hw.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "sdkconfig.h"

#if CONFIG_BRIDGE_LED_WS2812
#include "driver/rmt_tx.h"
#endif

static const char *TAG = "board_hw";

#define BOARD_LED_GPIO CONFIG_BRIDGE_LED_GPIO

#if CONFIG_BRIDGE_LED_WS2812
#define WS2812_RMT_RES_HZ 10000000 /* 0.1 us per tick */

static rmt_channel_handle_t s_rmt_chan;
static rmt_encoder_handle_t s_rmt_enc;

static void ws2812_init(void)
{
    rmt_tx_channel_config_t tx_cfg = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .gpio_num = BOARD_LED_GPIO,
        .mem_block_symbols = 64,
        .resolution_hz = WS2812_RMT_RES_HZ,
        .trans_queue_depth = 2,
    };
    esp_err_t err = rmt_new_tx_channel(&tx_cfg, &s_rmt_chan);
    if (err == ESP_OK) {
        rmt_bytes_encoder_config_t enc_cfg = {
            .bit0 = { .level0 = 1, .duration0 = 3, .level1 = 0, .duration1 = 9 },
            .bit1 = { .level0 = 1, .duration0 = 9, .level1 = 0, .duration1 = 3 },
            .flags.msb_first = 1,
        };
        err = rmt_new_bytes_encoder(&enc_cfg, &s_rmt_enc);
    }
    if (err == ESP_OK) err = rmt_enable(s_rmt_chan);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "WS2812 init failed: %s", esp_err_to_name(err));
        s_rmt_chan = NULL;
    }
}
#endif

void board_hw_init(void)
{
    ESP_LOGI(TAG, "Board: %s", board_hw_name());
#if CONFIG_BRIDGE_LED_WS2812
    ws2812_init();
    ESP_LOGI(TAG, "Status LED: WS2812 on GPIO%d (%s)", BOARD_LED_GPIO,
#if CONFIG_BRIDGE_LED_WS2812_ORDER_RGB
             "RGB"
#else
             "GRB"
#endif
    );
#else
    gpio_config_t led_cfg = {
        .pin_bit_mask = (1ULL << BOARD_LED_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&led_cfg);
    ESP_LOGI(TAG, "Status LED: plain GPIO on GPIO%d", BOARD_LED_GPIO);
#endif
    board_hw_set_led_rgb(0, 0, 0);
}

void board_hw_set_led_rgb(uint8_t r, uint8_t g, uint8_t b)
{
#if CONFIG_BRIDGE_LED_WS2812
    if (!s_rmt_chan || !s_rmt_enc) return;
#if CONFIG_BRIDGE_LED_WS2812_ORDER_RGB
    uint8_t px[3] = { r, g, b };
#else
    uint8_t px[3] = { g, r, b };
#endif
    rmt_transmit_config_t tx = { .loop_count = 0 };
    if (rmt_transmit(s_rmt_chan, s_rmt_enc, px, sizeof(px), &tx) == ESP_OK) {
        rmt_tx_wait_all_done(s_rmt_chan, pdMS_TO_TICKS(100));
    }
#else
    gpio_set_level(BOARD_LED_GPIO, (r || g || b) ? 1 : 0);
#endif
}

const char *board_hw_name(void)
{
    return "ESP32-S3 (Waveshare S3 Mini)";
}
