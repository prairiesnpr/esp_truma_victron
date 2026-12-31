#pragma once
#include <stdint.h>
#include <stdbool.h>

void board_hw_init(void);
void board_hw_set_led_rgb(uint8_t r, uint8_t g, uint8_t b);
const char *board_hw_name(void);
