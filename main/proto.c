#include "proto.h"
#include "board_cfg.h"
#include "led_status.h"
#include "power_ctrl.h"
#include "tlsr_flasher.h"
#include "tlsr_sws.h"
#include "usb_link.h"

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <stdlib.h>
#include <string.h>

#define CSUM_SEED 0xAB34U

static tlsr_ctx_t s_ctx;
static bool s_ctx_ready = false;
static uint32_t s_flash_offset = 0;
static bool s_passthrough = false;
static uint32_t s_passthrough_baud = 115200;
static int64_t s_last_cmd_us = 0;

static uint8_t s_rx_payload[PROTO_MAX_PAYLOAD];
static uint8_t s_tx_frame[PROTO_MAX_PAYLOAD + 16];

static uint32_t read_u32_be(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

static uint32_t read_u32_le(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static uint16_t read_u16_le(const uint8_t *p) {
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

static void send_answer(uint8_t cmd, const uint8_t *data, uint32_t len) {
    if (len + 9 > sizeof(s_tx_frame)) return;
    s_tx_frame[0] = 'A';
    s_tx_frame[1] = 'T';
    s_tx_frame[2] = cmd;
    s_tx_frame[3] = (uint8_t)(len >> 24);
    s_tx_frame[4] = (uint8_t)(len >> 16);
    s_tx_frame[5] = (uint8_t)(len >> 8);
    s_tx_frame[6] = (uint8_t)len;

    uint16_t sum = CSUM_SEED;
    sum = (uint16_t)(sum + s_tx_frame[2] + s_tx_frame[3] + s_tx_frame[4] +
                     s_tx_frame[5] + s_tx_frame[6]);
    for (uint32_t i = 0; i < len; i++) {
        s_tx_frame[7 + i] = data[i];
        sum = (uint16_t)(sum + data[i]);
    }
    s_tx_frame[7 + len] = (uint8_t)(sum >> 8);
    s_tx_frame[8 + len] = (uint8_t)sum;

    usb_link_write(s_tx_frame, len + 9, 2000);
}

static bool read_exact(uint8_t *dst, size_t n, uint32_t timeout_ms) {
    size_t got = 0;
    int64_t deadline = esp_timer_get_time() + ((int64_t)timeout_ms * 1000LL);
    while (got < n) {
        int r = usb_link_read(dst + got, n - got, 50);
        if (r > 0) {
            got += (size_t)r;
        } else if (esp_timer_get_time() >= deadline) {
            return false;
        }
    }
    return true;
}

static bool read_frame(uint8_t *out_cmd, uint32_t *out_len) {
    uint8_t b = 0;
    int state = 0;
    while (state < 2) {
        int r = usb_link_read(&b, 1, 200);
        if (r <= 0) {
            return false;
        }
        if (state == 0) {
            if (b == 'A') state = 1;
        } else {
            if (b == 'T') state = 2;
            else if (b == 'A') state = 1;
            else state = 0;
        }
    }

    uint8_t hdr[5];
    if (!read_exact(hdr, 5, 1000)) return false;

    uint8_t cmd = hdr[0];
    uint32_t len = read_u32_be(hdr + 1);
    if (len > PROTO_MAX_PAYLOAD) {
        return false;
    }

    if (len > 0 && !read_exact(s_rx_payload, len, 2000)) {
        return false;
    }

    uint8_t csum_bytes[2];
    if (!read_exact(csum_bytes, 2, 1000)) {
        return false;
    }

    uint16_t got_sum = (uint16_t)(((uint16_t)csum_bytes[0] << 8) | csum_bytes[1]);
    uint16_t calc = CSUM_SEED;
    for (int i = 0; i < 5; i++) calc = (uint16_t)(calc + hdr[i]);
    for (uint32_t i = 0; i < len; i++) calc = (uint16_t)(calc + s_rx_payload[i]);

    if (calc != got_sum) {
        return false;
    }

    *out_cmd = cmd;
    *out_len = len;
    return true;
}

static void ensure_ctx(void) {
    if (!s_ctx_ready) {
        tlsr_flasher_init(&s_ctx, TLSR_PIN_SWS, TLSR_PIN_TXD, TLSR_PIN_RXD, TLSR_PIN_RST);
        s_ctx_ready = true;
    }
}

static void idle_cleanup(void) {
    if (s_ctx_ready) {
        tlsr_flasher_end(&s_ctx);
        s_ctx_ready = false;
    }
    s_last_cmd_us = 0;
}

static void run_passthrough(void) {
    uint8_t buf[256];
    int n = uart_read_bytes(TLSR_TARGET_UART, buf, sizeof(buf), pdMS_TO_TICKS(5));
    if (n > 0) {
        usb_link_write(buf, (size_t)n, 200);
    }
}

static void dispatch_cmd(uint8_t cmd, const uint8_t *data, uint32_t len) {
    uint8_t resp[36];

    switch (cmd) {
        case CMD_GET_VERSION:
            resp[0] = (uint8_t)(FLASHER_VERSION >> 24);
            resp[1] = (uint8_t)(FLASHER_VERSION >> 16);
            resp[2] = (uint8_t)(FLASHER_VERSION >> 8);
            resp[3] = (uint8_t)FLASHER_VERSION;
            send_answer(cmd, resp, 4);
            break;

        case CMD_RESET_ESP:
            send_answer(cmd, NULL, 0);
            vTaskDelay(pdMS_TO_TICKS(100));
            esp_restart();
            break;

        case CMD_SET_POWER:
            if (len >= 1) {
                power_ctrl_set(data[0] != 0);
            }
            send_answer(cmd, NULL, 0);
            break;

        case CMD_SET_TESTP:
            if (len >= 1 && TLSR_PIN_SWS >= 0) {
                gpio_set_direction((gpio_num_t)TLSR_PIN_SWS, GPIO_MODE_OUTPUT);
                gpio_set_level((gpio_num_t)TLSR_PIN_SWS, data[0] ? 1 : 0);
            }
            send_answer(cmd, NULL, 0);
            break;

        case CMD_RESET:
            if (TLSR_PIN_RST >= 0) {
                gpio_set_direction((gpio_num_t)TLSR_PIN_RST, GPIO_MODE_OUTPUT);
                gpio_set_level((gpio_num_t)TLSR_PIN_RST, 0);
                vTaskDelay(pdMS_TO_TICKS(200));
                gpio_set_level((gpio_num_t)TLSR_PIN_RST, 1);
            }
            send_answer(cmd, NULL, 0);
            break;

        case CMD_SELECT_PORT:
            /* Retained as no-op for wire-protocol compatibility */
            break;

        case CMD_SELECT_TLSR:
            ensure_ctx();
            {
                bool ok;
                if (len >= 1 && data[0] == 1) {
                    ok = tlsr_flasher_begin_sws(&s_ctx);
                } else if (len >= 3 && data[0] == 0) {
                    ok = tlsr_flasher_begin_uart_pins(&s_ctx, data[1], data[2]);
                } else {
                    ok = tlsr_flasher_begin(&s_ctx);
                }
                if (ok) {
                    resp[0] = 1;
                    resp[1] = s_ctx.version;
                    resp[2] = (uint8_t)s_ctx.chip_id;
                    resp[3] = (uint8_t)(s_ctx.chip_id >> 8);
                    resp[4] = (uint8_t)(s_ctx.jedec_id >> 16);
                    resp[5] = (uint8_t)(s_ctx.jedec_id >> 8);
                    resp[6] = (uint8_t)s_ctx.jedec_id;
                    send_answer(cmd, resp, 7);
                    s_flash_offset = 0;
                    led_status_blink(2);
                } else {
                    resp[0] = 0;
                    size_t dlen = (s_ctx.debug_len > 32) ? 32 : s_ctx.debug_len;
                    if (dlen > 0) memcpy(resp + 1, s_ctx.debug_buf, dlen);
                    send_answer(cmd, resp, (uint32_t)(1 + dlen));
                }
            }
            break;

        case CMD_SET_OFFSET:
            if (len >= 4) {
                s_flash_offset = read_u32_be(data);
                send_answer(cmd, NULL, 0);
            }
            break;

        case CMD_READ_FLASH:
            if (!s_ctx_ready || !s_ctx.is_connected) return;
            if (s_flash_offset >= s_ctx.flash_size) {
                resp[0] = 0;
                send_answer(CMD_COMPLETE, resp, 1);
            } else {
                uint8_t fbuf[256];
                uint32_t rem = s_ctx.flash_size - s_flash_offset;
                uint32_t cur = (rem >= 256) ? 256 : rem;
                if (tlsr_flasher_read(&s_ctx, s_flash_offset, fbuf, cur)) {
                    s_flash_offset += cur;
                    send_answer(CMD_READ_FLASH, fbuf, cur);
                } else {
                    resp[0] = 0;
                    send_answer(CMD_COMPLETE, resp, 1);
                }
            }
            break;

        case CMD_WRITE_FLASH:
#if defined(CONFIG_TLSR_READ_ONLY)
            resp[0] = 0xEE; /* Read-only guard active */
            resp[1] = 0x52; /* 'R' */
            resp[2] = 0x4F; /* 'O' */
            send_answer(CMD_COMPLETE, resp, 3);
#else
            if (!s_ctx_ready || !s_ctx.is_connected) return;
            if (tlsr_flasher_write(&s_ctx, s_flash_offset, data, len)) {
                s_flash_offset += len;
                send_answer(CMD_WRITE_FLASH, NULL, 0);
            } else {
                size_t dlen = (s_ctx.debug_len > 32) ? 32 : s_ctx.debug_len;
                if (dlen > 0) memcpy(resp, s_ctx.debug_buf, dlen);
                send_answer(CMD_COMPLETE, resp, (uint32_t)dlen);
            }
#endif
            break;

        case CMD_ERASE_ALL:
#if defined(CONFIG_TLSR_READ_ONLY)
            resp[0] = 0xEE;
            resp[1] = 0x52;
            resp[2] = 0x4F;
            send_answer(CMD_COMPLETE, resp, 3);
#else
            if (!s_ctx_ready || !s_ctx.is_connected) return;
            tlsr_flasher_erase_all(&s_ctx);
            send_answer(CMD_ERASE_ALL, NULL, 0);
#endif
            break;

        case CMD_PASS_THROUGH:
            if (len >= 4) {
                s_passthrough_baud = read_u32_be(data);
            }
            if (s_passthrough_baud == 0) s_passthrough_baud = 115200;
            tlsr_sws_uart_passthrough(s_passthrough_baud, TLSR_PIN_RXD, TLSR_PIN_TXD);
            {
                const char banner[] = ">>>\r\n";
                usb_link_write((const uint8_t *)banner, sizeof(banner) - 1, 500);
            }
            s_passthrough = true;
            break;

        case CMD_TLSR_SWS_INIT:
            ensure_ctx();
            {
                bool do_reset = !(len >= 1 && data[0] == 1);
                bool ok = tlsr_sws_init_debug(&s_ctx, do_reset);
                resp[0] = ok ? 1 : 0;
                resp[1] = (uint8_t)s_ctx.chip_id;
                resp[2] = (uint8_t)(s_ctx.chip_id >> 8);
                send_answer(cmd, resp, 3);
            }
            break;

        case CMD_TLSR_SWS_ATTACH_PASSIVE:
            ensure_ctx();
            {
                bool ok = tlsr_sws_attach_passive(&s_ctx);
                resp[0] = ok ? 1 : 0;
                resp[1] = (uint8_t)s_ctx.chip_id;
                resp[2] = (uint8_t)(s_ctx.chip_id >> 8);
                send_answer(cmd, resp, 3);
            }
            break;

        case CMD_TLSR_SWS_WRITE:
            ensure_ctx();
            if (len >= 4) {
                uint32_t addr = read_u32_le(data);
                bool ok = tlsr_sws_write_mem(&s_ctx, addr, data + 4, len - 4);
                resp[0] = ok ? 1 : 0;
            } else {
                resp[0] = 0;
            }
            send_answer(cmd, resp, 1);
            break;

        case CMD_TLSR_SWS_READ:
            ensure_ctx();
            if (len >= 6) {
                uint32_t addr = read_u32_le(data);
                uint16_t rlen = read_u16_le(data + 4);
                if (rlen > 512) rlen = 512;
                uint8_t *rbuf = (uint8_t *)malloc((size_t)rlen + 1 + 32);
                if (rbuf != NULL) {
                    bool ok = tlsr_sws_read_mem(&s_ctx, addr, rbuf + 1, rlen);
                    rbuf[0] = ok ? 1 : 0;
                    memcpy(rbuf + 1 + rlen, s_ctx.debug_buf, 32);
                    send_answer(cmd, rbuf, (uint32_t)(rlen + 1 + 32));
                    free(rbuf);
                } else {
                    resp[0] = 0;
                    send_answer(cmd, resp, 1);
                }
            } else {
                resp[0] = 0;
                send_answer(cmd, resp, 1);
            }
            break;

        case CMD_TLSR_BKPT_SET:
            ensure_ctx();
            if (len >= 5) {
                bool ok = tlsr_sws_set_breakpoint(&s_ctx, data[0], read_u32_le(data + 1));
                resp[0] = ok ? 1 : 0;
            } else {
                resp[0] = 0;
            }
            send_answer(cmd, resp, 1);
            break;

        case CMD_TLSR_BKPT_CLR:
            ensure_ctx();
            if (len >= 1) {
                bool ok = tlsr_sws_clear_breakpoint(&s_ctx, data[0]);
                resp[0] = ok ? 1 : 0;
            } else {
                resp[0] = 0;
            }
            send_answer(cmd, resp, 1);
            break;

        case CMD_TLSR_BKPT_STATUS:
            ensure_ctx();
            {
                uint8_t sbuf[18] = {0};
                if (tlsr_sws_read_breakpoint_status(&s_ctx, sbuf)) {
                    send_answer(cmd, sbuf, 18);
                } else {
                    resp[0] = 0;
                    send_answer(cmd, resp, 1);
                }
            }
            break;

        case CMD_TLSR_CPU_HALT:
            ensure_ctx();
            resp[0] = tlsr_sws_halt(&s_ctx) ? 1 : 0;
            send_answer(cmd, resp, 1);
            break;

        case CMD_TLSR_CPU_RESUME:
            ensure_ctx();
            {
                bool was_reboot = false;
                bool ok = tlsr_sws_resume(&s_ctx, &was_reboot);
                resp[0] = ok ? 1 : 0;
                resp[1] = was_reboot ? 1 : 0;
                send_answer(cmd, resp, 2);
            }
            break;

        case CMD_TLSR_CPU_REGS:
            ensure_ctx();
            {
                uint32_t regs[17] = {0};
                if (tlsr_sws_read_regs(&s_ctx, regs)) {
                    send_answer(cmd, (const uint8_t *)regs, sizeof(regs));
                } else {
                    resp[0] = 0;
                    send_answer(cmd, resp, 1);
                }
            }
            break;

        case CMD_TLSR_REBOOT:
            ensure_ctx();
            resp[0] = tlsr_sws_reboot(&s_ctx) ? 1 : 0;
            send_answer(cmd, resp, 1);
            break;

        case CMD_TLSR_HW_RESET:
            ensure_ctx();
            {
                uint32_t ms = (len >= 4) ? read_u32_le(data) : 50;
                tlsr_sws_hw_reset(&s_ctx, ms);
                resp[0] = 1;
                send_answer(cmd, resp, 1);
            }
            break;

        case CMD_TLSR_SWS_IS_HALTED:
            ensure_ctx();
            {
                bool halted = false;
                bool ok = tlsr_sws_is_halted(&s_ctx, &halted);
                resp[0] = ok ? 1 : 0;
                resp[1] = halted ? 1 : 0;
                send_answer(cmd, resp, 2);
            }
            break;

        default:
            break;
    }
}

void proto_init(void) {
    s_ctx_ready = false;
    s_flash_offset = 0;
    s_passthrough = false;
    s_last_cmd_us = 0;
}

void proto_run_forever(void) {
    const int64_t timeout_us = (int64_t)CONFIG_IDLE_TIMEOUT_MS * 1000LL;
    uint8_t cmd = 0;
    uint32_t len = 0;

    while (true) {
        if (s_passthrough) {
            run_passthrough();
            continue;
        }
        if (read_frame(&cmd, &len)) {
            dispatch_cmd(cmd, s_rx_payload, len);
            s_last_cmd_us = esp_timer_get_time();
        } else if (s_last_cmd_us != 0 &&
                   (esp_timer_get_time() - s_last_cmd_us) > timeout_us) {
            idle_cleanup();
        }
    }
}
