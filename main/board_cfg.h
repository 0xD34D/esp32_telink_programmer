#pragma once

#include "sdkconfig.h"

#define TLSR_PIN_SWS            CONFIG_SWS_PIN
#define TLSR_PIN_TXD            CONFIG_TXD_PIN
#define TLSR_PIN_RXD            CONFIG_RXD_PIN
#define TLSR_PIN_RST            CONFIG_RST_PIN

#define TLSR_PWR_PINS           { CONFIG_PWR_PIN_0, \
                                  CONFIG_PWR_PIN_1, \
                                  CONFIG_PWR_PIN_2, \
                                  CONFIG_PWR_PIN_3 }

#define TLSR_PIN_LED            CONFIG_LED_PIN
#ifdef CONFIG_LED_ACTIVE_LOW
#define TLSR_LED_ACTIVE_LOW     1
#else
#define TLSR_LED_ACTIVE_LOW     0
#endif

/* UART port used for target SWS activation, floader, and passthrough */
#define TLSR_TARGET_UART        UART_NUM_1

/* Host transport selection: zero external dependencies */
#if CONFIG_SOC_USB_SERIAL_JTAG_SUPPORTED
#define HOST_LINK_USB_JTAG      1
#else
#define HOST_LINK_UART0         1
#endif
