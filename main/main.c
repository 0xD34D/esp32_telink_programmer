#include "board_cfg.h"
#include "led_status.h"
#include "power_ctrl.h"
#include "proto.h"
#include "usb_link.h"

#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static void proto_task(void *arg) {
    (void)arg;
    proto_init();
    proto_run_forever();
}

void app_main(void) {
    power_ctrl_init();
    led_status_init();

    if (TLSR_PIN_RST >= 0) {
        gpio_set_direction((gpio_num_t)TLSR_PIN_RST, GPIO_MODE_OUTPUT);
        gpio_set_level((gpio_num_t)TLSR_PIN_RST, 1);
    }

    usb_link_init();
    led_status_blink(3);

    xTaskCreate(proto_task, "telink_proto", 8192, NULL, 5, NULL);
}
