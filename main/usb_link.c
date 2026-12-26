#include "usb_link.h"
#include "board_cfg.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#if defined(HOST_LINK_USB_JTAG)

#include "driver/usb_serial_jtag.h"

#define USB_JTAG_RX_BUF 2048
#define USB_JTAG_TX_BUF 2048

void usb_link_init(void) {
    usb_serial_jtag_driver_config_t cfg = {
        .rx_buffer_size = USB_JTAG_RX_BUF,
        .tx_buffer_size = USB_JTAG_TX_BUF,
    };
    usb_serial_jtag_driver_install(&cfg);
}

int usb_link_read(uint8_t *buf, size_t max_len, uint32_t timeout_ms) {
    return usb_serial_jtag_read_bytes(buf, max_len, pdMS_TO_TICKS(timeout_ms));
}

int usb_link_write(const uint8_t *buf, size_t len, uint32_t timeout_ms) {
    if (len == 0 || buf == NULL) return 0;
    size_t sent = 0;
    TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(timeout_ms);
    while (sent < len) {
        int n = usb_serial_jtag_write_bytes(buf + sent, len - sent, pdMS_TO_TICKS(50));
        if (n > 0) {
            sent += (size_t)n;
        }
        if ((int32_t)(xTaskGetTickCount() - deadline) >= 0) {
            break;
        }
    }
    return (int)sent;
}

#else /* UART0 fallback for targets without USB-Serial-JTAG */

#include "driver/uart.h"

#define HOST_UART_PORT   UART_NUM_0
#define HOST_UART_BAUD   115200
#define HOST_UART_RX_BUF 2048
#define HOST_UART_TX_BUF 2048

void usb_link_init(void) {
    uart_config_t cfg = {
        .baud_rate = HOST_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    uart_driver_install(HOST_UART_PORT, HOST_UART_RX_BUF, HOST_UART_TX_BUF, 0, NULL, 0);
    uart_param_config(HOST_UART_PORT, &cfg);
}

int usb_link_read(uint8_t *buf, size_t max_len, uint32_t timeout_ms) {
    return uart_read_bytes(HOST_UART_PORT, buf, max_len, pdMS_TO_TICKS(timeout_ms));
}

int usb_link_write(const uint8_t *buf, size_t len, uint32_t timeout_ms) {
    (void)timeout_ms;
    if (len == 0 || buf == NULL) return 0;
    return uart_write_bytes(HOST_UART_PORT, buf, len);
}

#endif
