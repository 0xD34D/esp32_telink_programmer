#include "tlsr_sws.h"
#include "board_cfg.h"
#include "power_ctrl.h"
#include "tlsr_sws_rmt.h"

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <string.h>

#define SWS_DBG_DIV      127U
#define SWS_DBG_U1       50U
#define SWS_DBG_U4       200U
#define SWS_DBG_THRESH   120U

static bool s_uart_installed = false;

static const uint8_t s_halt_pkt[35] = {
    0xE8, 0xE8, 0x08, 0x0F, 0xEF, 0xEF, 0xEF, 0xEF, 0xEF, 0xEF,
    0xEF, 0xEF, 0xEF, 0x08, 0xEF, 0xEF, 0xEF, 0xEF, 0x0F, 0xEF,
    0xEF, 0xEF, 0xEF, 0xEF, 0xEF, 0xEF, 0xEF, 0xEF, 0xE8, 0xE8,
    0x08, 0x08, 0x08, 0x08, 0xE8
};

static bool ensure_rmt(const tlsr_ctx_t *ctx) {
    if (ctx == NULL || ctx->pin_sws < 0) return false;
    tlsr_sws_uart_end();
    return tlsr_sws_rmt_init(ctx->pin_sws, SWS_DBG_U1, SWS_DBG_U4, SWS_DBG_THRESH);
}

static void target_uart_open(uint32_t baud, int8_t pin_rxd, int8_t pin_txd) {
    tlsr_sws_rmt_deinit();
    tlsr_sws_uart_end();

    uart_config_t cfg = {
        .baud_rate = (int)baud,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    uart_driver_install(TLSR_TARGET_UART, 4096, 2048, 0, NULL, 0);
    uart_param_config(TLSR_TARGET_UART, &cfg);
    uart_set_pin(TLSR_TARGET_UART,
                 (pin_txd >= 0) ? pin_txd : UART_PIN_NO_CHANGE,
                 (pin_rxd >= 0) ? pin_rxd : UART_PIN_NO_CHANGE,
                 UART_PIN_NO_CHANGE,
                 UART_PIN_NO_CHANGE);
    s_uart_installed = true;
    vTaskDelay(pdMS_TO_TICKS(10));
}

void tlsr_sws_uart_end(void) {
    if (s_uart_installed) {
        uart_driver_delete(TLSR_TARGET_UART);
        s_uart_installed = false;
    }
}

void tlsr_sws_port_for_load(const tlsr_ctx_t *ctx) {
    target_uart_open(TLSR_SWS_BAUD, -1, ctx->pin_sws);
}

void tlsr_sws_port_for_module(const tlsr_ctx_t *ctx) {
    target_uart_open(TLSR_FAST_BAUD, ctx->pin_rxd, ctx->pin_txd);
}

void tlsr_sws_uart_passthrough(uint32_t baud, int8_t pin_rxd, int8_t pin_txd) {
    target_uart_open(baud, pin_rxd, pin_txd);
}

static void sws_enc_byte(uint8_t v, bool first, uint8_t *out) {
    out[0] = first ? 0xE8 : 0xEF;
    out[1] = out[2] = out[3] = out[4] = 0xEF;
    if (v & 0x80) out[0] &= 0x0F;
    if (v & 0x40) out[1] &= 0xE8;
    if (v & 0x20) out[1] &= 0x0F;
    if (v & 0x10) out[2] &= 0xE8;
    if (v & 0x08) out[2] &= 0x0F;
    if (v & 0x04) out[3] &= 0xE8;
    if (v & 0x02) out[3] &= 0x0F;
    if (v & 0x01) out[4] &= 0xE8;
}

void tlsr_sws_uart_write(const tlsr_ctx_t *ctx, uint32_t addr, const uint8_t *data, size_t n) {
    (void)ctx;
    const uint8_t hdr[5] = {
        0x5A,
        (uint8_t)(addr >> 16),
        (uint8_t)(addr >> 8),
        (uint8_t)addr,
        0x00,
    };
    uint8_t enc[5];
    for (int i = 0; i < 5; i++) {
        sws_enc_byte(hdr[i], i == 0, enc);
        uart_write_bytes(TLSR_TARGET_UART, enc, 5);
    }
    for (size_t i = 0; i < n; i++) {
        sws_enc_byte(data[i], false, enc);
        uart_write_bytes(TLSR_TARGET_UART, enc, 5);
    }
    sws_enc_byte(0xFF, true, enc);
    uart_write_bytes(TLSR_TARGET_UART, enc, 5);
    uart_wait_tx_done(TLSR_TARGET_UART, pdMS_TO_TICKS(500));
}

void tlsr_sws_uart_write1(const tlsr_ctx_t *ctx, uint32_t addr, uint8_t val) {
    tlsr_sws_uart_write(ctx, addr, &val, 1);
}

void tlsr_sws_activate(const tlsr_ctx_t *ctx, uint32_t activate_ms, bool power_cycle) {
    if (power_cycle) {
        power_ctrl_set(false);
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    tlsr_sws_port_for_load(ctx);

    if (ctx->pin_reset >= 0) {
        gpio_num_t rst = (gpio_num_t)ctx->pin_reset;
        gpio_set_direction(rst, GPIO_MODE_OUTPUT);
        gpio_set_level(rst, 0);
        vTaskDelay(pdMS_TO_TICKS(50));

        if (power_cycle) {
            power_ctrl_set(true);
            vTaskDelay(pdMS_TO_TICKS(20));
        }

        for (int i = 0; i < 8; i++) {
            uart_write_bytes(TLSR_TARGET_UART, s_halt_pkt, sizeof(s_halt_pkt));
        }
        vTaskDelay(pdMS_TO_TICKS(5));

        gpio_set_level(rst, 1);

        int64_t end_us = esp_timer_get_time() + ((int64_t)activate_ms * 1000LL);
        while (esp_timer_get_time() < end_us) {
            uart_write_bytes(TLSR_TARGET_UART, s_halt_pkt, sizeof(s_halt_pkt));
            vTaskDelay(pdMS_TO_TICKS(1));
        }
        uart_wait_tx_done(TLSR_TARGET_UART, pdMS_TO_TICKS(200));
    }
}

bool tlsr_sws_read_mem(tlsr_ctx_t *ctx, uint32_t addr, uint8_t *data, size_t len) {
    if (!ensure_rmt(ctx) || len == 0 || data == NULL) return false;
    return tlsr_sws_rmt_read(addr, data, len, (uint16_t *)ctx->debug_buf);
}

bool tlsr_sws_write_mem(tlsr_ctx_t *ctx, uint32_t addr, const uint8_t *data, size_t len) {
    if (!ensure_rmt(ctx) || len == 0 || data == NULL) return false;
    return tlsr_sws_rmt_write(addr, data, len);
}

static bool sws_attach_common(tlsr_ctx_t *ctx) {
    if (!ensure_rmt(ctx)) return false;

    uint8_t div = SWS_DBG_DIV;
    tlsr_sws_rmt_write(0x00B2, &div, 1);
    esp_rom_delay_us(50);

    uint8_t b2_val = 0;
    if (tlsr_sws_rmt_read(0x00B2, &b2_val, 1, (uint16_t *)ctx->debug_buf) && b2_val == SWS_DBG_DIV) {
        uint8_t cid[2] = {0};
        if (tlsr_sws_rmt_read(0x007E, cid, 2, NULL)) {
            ctx->chip_id = (uint16_t)(cid[0] | ((uint16_t)cid[1] << 8));
        }
        ctx->is_connected = true;
        return true;
    }
    return false;
}

bool tlsr_sws_init_debug(tlsr_ctx_t *ctx, bool do_reset) {
    if (ctx == NULL || ctx->pin_sws < 0) return false;
    if (do_reset) {
        tlsr_sws_activate(ctx, 100, true);
    }
    return sws_attach_common(ctx);
}

bool tlsr_sws_attach_passive(tlsr_ctx_t *ctx) {
    if (ctx == NULL || ctx->pin_sws < 0) return false;
    return sws_attach_common(ctx);
}

bool tlsr_sws_halt(tlsr_ctx_t *ctx) {
    if (!ensure_rmt(ctx)) return false;

    bool halted = false;
    if (tlsr_sws_is_halted(ctx, &halted) && halted) {
        return true;
    }

    uint8_t div = SWS_DBG_DIV;
    /* Non-destructive stall (0x06). NEVER write 0x05 here (resets PC to 0). */
    uint8_t stall = 0x06;
    tlsr_sws_rmt_write(0x00B2, &div, 1);
    tlsr_sws_rmt_write(0x0602, &stall, 1);
    tlsr_sws_rmt_write(0x00B2, &div, 1);
    return true;
}

bool tlsr_sws_is_halted(tlsr_ctx_t *ctx, bool *out_halted) {
    if (!ensure_rmt(ctx) || out_halted == NULL) return false;

    uint8_t c02 = 0;
    if (tlsr_sws_rmt_read(0x0602, &c02, 1, NULL) && c02 == 0x06) {
        *out_halted = true;
        return true;
    }
    uint8_t b0 = 0, b1 = 0;
    tlsr_sws_rmt_read(0x0613, &b0, 1, NULL);
    tlsr_sws_rmt_read(0x0617, &b1, 1, NULL);
    *out_halted = ((b0 & 0x80) != 0) || ((b1 & 0x80) != 0);
    return true;
}

bool tlsr_sws_resume(tlsr_ctx_t *ctx, bool *out_was_reboot) {
    if (!ensure_rmt(ctx)) return false;

    uint8_t div = SWS_DBG_DIV;
    tlsr_sws_rmt_write(0x00B2, &div, 1);

    uint32_t zero_anchor = 0;
    tlsr_sws_rmt_write(0x061C, (const uint8_t *)&zero_anchor, 4);

    for (int slot = 0; slot < 4; slot++) {
        uint8_t ctrl = 0;
        if (tlsr_sws_rmt_read(0x0613 + (uint32_t)(slot * 4), &ctrl, 1, NULL)) {
            if (ctrl & 0x80) {
                uint8_t zero = 0x00;
                tlsr_sws_rmt_write(0x0613 + (uint32_t)(slot * 4), &zero, 1);
            }
        }
    }

    uint8_t cpu_ctrl = 0;
    if (tlsr_sws_rmt_read(0x0602, &cpu_ctrl, 1, NULL)) {
        if (cpu_ctrl == 0x06 || (cpu_ctrl & 0x02)) {
            uint8_t run = 0x08;
            tlsr_sws_rmt_write(0x0602, &run, 1);
        }
    }

    if (out_was_reboot) *out_was_reboot = false;
    return true;
}

bool tlsr_sws_reboot(tlsr_ctx_t *ctx) {
    if (!ensure_rmt(ctx)) return false;
    uint8_t rst = 0x20; /* FLD_PWDN_CTRL_REBOOT */
    return tlsr_sws_rmt_write(0x006F, &rst, 1);
}

void tlsr_sws_hw_reset(tlsr_ctx_t *ctx, uint32_t low_ms) {
    if (ctx == NULL || ctx->pin_reset < 0) return;

    tlsr_sws_rmt_deinit();
    tlsr_sws_uart_end();

    /* Tri-state SWS pin to prevent parasitic backfeed through ESD diodes */
    if (ctx->pin_sws >= 0) {
        gpio_set_direction((gpio_num_t)ctx->pin_sws, GPIO_MODE_INPUT);
        gpio_pullup_dis((gpio_num_t)ctx->pin_sws);
        gpio_pulldown_dis((gpio_num_t)ctx->pin_sws);
    }

    gpio_num_t rst = (gpio_num_t)ctx->pin_reset;
    gpio_set_direction(rst, GPIO_MODE_OUTPUT);
    gpio_set_level(rst, 0);
    vTaskDelay(pdMS_TO_TICKS(low_ms));
    gpio_set_level(rst, 1);
    vTaskDelay(pdMS_TO_TICKS(150));

    if (ctx->pin_sws >= 0) {
        ensure_rmt(ctx);
    }
}

bool tlsr_sws_set_breakpoint(tlsr_ctx_t *ctx, uint8_t slot, uint32_t addr) {
    if (!ensure_rmt(ctx) || slot >= 4) return false;

    uint8_t div = SWS_DBG_DIV;
    tlsr_sws_rmt_write(0x00B2, &div, 1);

    uint8_t bp[4] = {
        (uint8_t)addr,
        (uint8_t)(addr >> 8),
        (uint8_t)(addr >> 16),
        0x01,
    };
    tlsr_sws_rmt_write(0x0610 + (uint32_t)(slot * 4), bp, 4);

    uint8_t verify[4] = {0};
    if (!tlsr_sws_rmt_read(0x0610 + (uint32_t)(slot * 4), verify, 4, NULL)) return false;
    return (verify[0] == bp[0] && verify[1] == bp[1] && verify[2] == bp[2] &&
            (verify[3] & 0x01) == 0x01);
}

bool tlsr_sws_clear_breakpoint(tlsr_ctx_t *ctx, uint8_t slot) {
    if (!ensure_rmt(ctx) || slot >= 4) return false;

    uint8_t div = SWS_DBG_DIV;
    tlsr_sws_rmt_write(0x00B2, &div, 1);

    uint8_t zero = 0x00;
    tlsr_sws_rmt_write(0x0613 + (uint32_t)(slot * 4), &zero, 1);

    uint8_t verify = 0xFF;
    if (!tlsr_sws_rmt_read(0x0613 + (uint32_t)(slot * 4), &verify, 1, NULL)) return false;
    return (verify & 0x81) == 0x00;
}

bool tlsr_sws_read_breakpoint_status(tlsr_ctx_t *ctx, uint8_t *status_out18) {
    if (!ensure_rmt(ctx) || status_out18 == NULL) return false;
    if (!tlsr_sws_rmt_read(0x0602, &status_out18[0], 1, NULL)) return false;
    if (!tlsr_sws_rmt_read(0x0610, &status_out18[1], 16, NULL)) return false;
    status_out18[17] = 0;
    return true;
}

bool tlsr_sws_read_regs(tlsr_ctx_t *ctx, uint32_t *regs_out17) {
    if (!ensure_rmt(ctx) || regs_out17 == NULL) return false;
    return tlsr_sws_rmt_read(0x0680, (uint8_t *)regs_out17, 68, NULL);
}
