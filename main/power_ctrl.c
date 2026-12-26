#include "power_ctrl.h"
#include "board_cfg.h"

#include "driver/gpio.h"

static const int8_t s_pwr_pins[] = TLSR_PWR_PINS;
static const size_t s_pwr_count = sizeof(s_pwr_pins) / sizeof(s_pwr_pins[0]);

void power_ctrl_init(void) {
    for (size_t i = 0; i < s_pwr_count; i++) {
        if (s_pwr_pins[i] < 0) continue;
        gpio_num_t pin = (gpio_num_t)s_pwr_pins[i];
        gpio_set_direction(pin, GPIO_MODE_OUTPUT);
        gpio_set_level(pin, 1);
    }
}

void power_ctrl_set(bool on) {
    int level = on ? 1 : 0;
    for (size_t i = 0; i < s_pwr_count; i++) {
        if (s_pwr_pins[i] < 0) continue;
        gpio_num_t pin = (gpio_num_t)s_pwr_pins[i];
        gpio_set_direction(pin, GPIO_MODE_INPUT);
    }
    for (size_t i = 0; i < s_pwr_count; i++) {
        if (s_pwr_pins[i] < 0) continue;
        gpio_num_t pin = (gpio_num_t)s_pwr_pins[i];
        gpio_set_level(pin, level);
    }
    for (size_t i = 0; i < s_pwr_count; i++) {
        if (s_pwr_pins[i] < 0) continue;
        gpio_num_t pin = (gpio_num_t)s_pwr_pins[i];
        gpio_set_direction(pin, GPIO_MODE_OUTPUT);
    }
}
