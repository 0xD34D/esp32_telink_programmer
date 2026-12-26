#pragma once

#include <stdint.h>

void led_status_init(void);
void led_status_blink(uint8_t count);
void led_status_set(uint8_t level);
