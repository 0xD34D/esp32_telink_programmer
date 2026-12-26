#include "led_status.h"
#include "board_cfg.h"

#include "driver/ledc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#if (TLSR_PIN_LED >= 0)

#define LED_LEDC_MODE    LEDC_LOW_SPEED_MODE
#define LED_LEDC_TIMER   LEDC_TIMER_0
#define LED_LEDC_CHANNEL LEDC_CHANNEL_0

static uint32_t level_to_duty(uint8_t level) {
#if TLSR_LED_ACTIVE_LOW
    return (uint32_t)(255 - level);
#else
    return (uint32_t)level;
#endif
}

void led_status_init(void) {
    ledc_timer_config_t tcfg = {
        .speed_mode = LED_LEDC_MODE,
        .timer_num = LED_LEDC_TIMER,
        .duty_resolution = LEDC_TIMER_8_BIT,
        .freq_hz = 5000,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ledc_timer_config(&tcfg);

    ledc_channel_config_t ccfg = {
        .speed_mode = LED_LEDC_MODE,
        .channel = LED_LEDC_CHANNEL,
        .timer_sel = LED_LEDC_TIMER,
        .intr_type = LEDC_INTR_DISABLE,
        .gpio_num = TLSR_PIN_LED,
        .duty = level_to_duty(0),
        .hpoint = 0,
    };
    ledc_channel_config(&ccfg);
}

void led_status_set(uint8_t level) {
    ledc_set_duty(LED_LEDC_MODE, LED_LEDC_CHANNEL, level_to_duty(level));
    ledc_update_duty(LED_LEDC_MODE, LED_LEDC_CHANNEL);
}

void led_status_blink(uint8_t count) {
    for (uint8_t i = 0; i < count; i++) {
        led_status_set(180);
        vTaskDelay(pdMS_TO_TICKS(40));
        led_status_set(0);
        vTaskDelay(pdMS_TO_TICKS(40));
    }
}

#else

void led_status_init(void) {}
void led_status_set(uint8_t level) { (void)level; }
void led_status_blink(uint8_t count) { (void)count; }

#endif
