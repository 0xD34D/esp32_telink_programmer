#include "tlsr_sws.h"
#include "board_cfg.h"
#include "power_ctrl.h"

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_cpu.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "soc/gpio_struct.h"

#include <string.h>

static bool s_uart_installed = false;
static bool s_pin_configured_bb = false;
static portMUX_TYPE s_sws_mux = portMUX_INITIALIZER_UNLOCKED;

static const uint8_t s_halt_pkt[35] = {
    0xE8, 0xE8, 0x08, 0x0F, 0xEF, 0xEF, 0xEF, 0xEF, 0xEF, 0xEF,
    0xEF, 0xEF, 0xEF, 0x08, 0xEF, 0xEF, 0xEF, 0xEF, 0x0F, 0xEF,
    0xEF, 0xEF, 0xEF, 0xEF, 0xEF, 0xEF, 0xEF, 0xEF, 0xE8, 0xE8,
    0x08, 0x08, 0x08, 0x08, 0xE8
};

static void target_uart_open(uint32_t baud, int8_t pin_rxd, int8_t pin_txd) {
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
    s_pin_configured_bb = false;
    target_uart_open(TLSR_SWS_BAUD, -1, ctx->pin_sws);
}

void tlsr_sws_port_for_module(const tlsr_ctx_t *ctx) {
    target_uart_open(TLSR_FAST_BAUD, ctx->pin_rxd, ctx->pin_txd);
}

void tlsr_sws_uart_passthrough(uint32_t baud, int8_t pin_rxd, int8_t pin_txd) {
    s_pin_configured_bb = false;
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

        /* Start streaming halt packets while RST is held LOW */
        for (int i = 0; i < 8; i++) {
            uart_write_bytes(TLSR_TARGET_UART, s_halt_pkt, sizeof(s_halt_pkt));
        }
        vTaskDelay(pdMS_TO_TICKS(5));

        /* Release RST while SWS is actively transmitting */
        gpio_set_level(rst, 1);

        int64_t end_us = esp_timer_get_time() + ((int64_t)activate_ms * 1000LL);
        while (esp_timer_get_time() < end_us) {
            uart_write_bytes(TLSR_TARGET_UART, s_halt_pkt, sizeof(s_halt_pkt));
            vTaskDelay(pdMS_TO_TICKS(1));
        }
        uart_wait_tx_done(TLSR_TARGET_UART, pdMS_TO_TICKS(200));
    }
}

/* =========================================================================
 * Bit-banged open-drain SWS helpers
 * ========================================================================= */

static inline uint32_t cpu_mhz(void) {
    return esp_rom_get_cpu_ticks_per_us();
}

static inline void sws_bb_delay_cycles(uint32_t cycles) {
    uint32_t start = esp_cpu_get_cycle_count();
    while ((esp_cpu_get_cycle_count() - start) < cycles) {
        __asm__ __volatile__("nop");
    }
}

static inline void sws_bb_set_low(int pin) {
#if defined(CONFIG_IDF_TARGET_ESP32C3)
    GPIO.out_w1tc.val = (1UL << pin);
#else
    if (pin < 32) GPIO.out_w1tc = (1UL << pin);
    else GPIO.out1_w1tc.val = (1UL << (pin - 32));
#endif
}

static inline void sws_bb_set_high(int pin) {
#if defined(CONFIG_IDF_TARGET_ESP32C3)
    GPIO.out_w1ts.val = (1UL << pin);
#else
    if (pin < 32) GPIO.out_w1ts = (1UL << pin);
    else GPIO.out1_w1ts.val = (1UL << (pin - 32));
#endif
}

static inline int sws_bb_read_pin(int pin) {
#if defined(CONFIG_IDF_TARGET_ESP32C3)
    return (int)((GPIO.in.val >> pin) & 1U);
#else
    if (pin < 32) return (int)((GPIO.in >> pin) & 1U);
    else return (int)((GPIO.in1.val >> (pin - 32)) & 1U);
#endif
}

static inline void sws_bb_set_pp(int pin) {
    GPIO.pin[pin].pad_driver = 0;
}

static inline void sws_bb_set_od(int pin) {
    GPIO.pin[pin].pad_driver = 1;
}

static inline void sws_bb_send_bit(int pin, uint8_t bit, uint32_t u1, uint32_t u4) {
    sws_bb_set_low(pin);
    sws_bb_delay_cycles(bit ? u4 : u1);
    sws_bb_set_high(pin);
    sws_bb_delay_cycles(bit ? u1 : u4);
}

static inline void sws_bb_send_byte(int pin, uint8_t byte, bool is_first, uint32_t u1, uint32_t u4) {
    sws_bb_send_bit(pin, is_first ? 1 : 0, u1, u4);
    for (int i = 7; i >= 0; i--) {
        sws_bb_send_bit(pin, (byte >> i) & 1U, u1, u4);
    }
    sws_bb_send_bit(pin, 0, u1, u4);
}

static inline void sws_bb_send_stop(int pin, uint32_t u1, uint32_t u4) {
    sws_bb_send_byte(pin, 0xFF, true, u1, u4);
}

static void sws_bb_configure_od(int pin) {
    gpio_reset_pin((gpio_num_t)pin);
    gpio_set_direction((gpio_num_t)pin, GPIO_MODE_INPUT_OUTPUT_OD);
    gpio_set_level((gpio_num_t)pin, 1);
    gpio_pullup_en((gpio_num_t)pin);
    esp_rom_delay_us(20);
}

static void sws_bb_write_mem(int pin, uint32_t addr, const uint8_t *data, size_t len, uint32_t u1, uint32_t u4) {
    if (len == 0 || data == NULL) return;
    /* Reconfigure and settle pull-up before every write to avoid corrupting leading bits */
    sws_bb_configure_od(pin);

    portENTER_CRITICAL(&s_sws_mux);
    sws_bb_set_pp(pin);
    sws_bb_send_byte(pin, 0x5A, true, u1, u4);
    sws_bb_send_byte(pin, (uint8_t)(addr >> 16), false, u1, u4);
    sws_bb_send_byte(pin, (uint8_t)(addr >> 8), false, u1, u4);
    sws_bb_send_byte(pin, (uint8_t)addr, false, u1, u4);
    sws_bb_send_byte(pin, 0x00, false, u1, u4); /* 0x00 = WRITE */
    for (size_t i = 0; i < len; i++) {
        sws_bb_send_byte(pin, data[i], false, u1, u4);
    }
    sws_bb_send_stop(pin, u1, u4);
    sws_bb_set_od(pin);
    portEXIT_CRITICAL(&s_sws_mux);
}

static bool sws_bb_read_byte(int pin, uint8_t *out_byte, uint32_t u1, uint32_t threshold, uint16_t *dbg_pulses) {
    if (dbg_pulses) memset(dbg_pulses, 0, 32);

    /* Master start-bit trigger */
    sws_bb_set_low(pin);
    sws_bb_delay_cycles(u1);
    sws_bb_set_high(pin);

    uint32_t t_rel = esp_cpu_get_cycle_count();
    while (sws_bb_read_pin(pin) == 0) {
        if ((esp_cpu_get_cycle_count() - t_rel) > 8000) {
            if (dbg_pulses) dbg_pulses[0] = 0xEEEE;
            return false;
        }
    }

    uint8_t val = 0;
    for (int i = 0; i < 8; i++) {
        uint32_t t_start = esp_cpu_get_cycle_count();
        while (sws_bb_read_pin(pin) != 0) {
            if ((esp_cpu_get_cycle_count() - t_start) > 48000) {
                if (dbg_pulses) dbg_pulses[i] = 0xAAAA;
                return false;
            }
        }
        uint32_t t_low = esp_cpu_get_cycle_count();
        while (sws_bb_read_pin(pin) == 0) {
            if ((esp_cpu_get_cycle_count() - t_low) > 48000) {
                if (dbg_pulses) dbg_pulses[i] = 0xBBBB;
                return false;
            }
        }
        uint32_t low_cycles = esp_cpu_get_cycle_count() - t_low;
        if (dbg_pulses && i < 16) {
            dbg_pulses[i] = (low_cycles > 65535) ? 65535 : (uint16_t)low_cycles;
        }
        val <<= 1;
        if (low_cycles > threshold) {
            val |= 1;
        }
    }

    /* Slave stop bit */
    uint32_t t_start = esp_cpu_get_cycle_count();
    while (sws_bb_read_pin(pin) != 0) {
        if ((esp_cpu_get_cycle_count() - t_start) > 48000) break;
    }
    uint32_t t_low = esp_cpu_get_cycle_count();
    while (sws_bb_read_pin(pin) == 0) {
        if ((esp_cpu_get_cycle_count() - t_low) > 48000) break;
    }
    if (dbg_pulses) {
        uint32_t low_cycles = esp_cpu_get_cycle_count() - t_low;
        dbg_pulses[8] = (low_cycles > 65535) ? 65535 : (uint16_t)low_cycles;
    }

    *out_byte = val;
    return true;
}

static bool sws_bb_read_one(tlsr_ctx_t *ctx, uint32_t cur_addr, uint8_t *out,
                            uint32_t u1, uint32_t u4, uint32_t threshold, bool save_dbg) {
    bool ok = false;
    for (int attempt = 0; attempt < 4 && !ok; attempt++) {
        portENTER_CRITICAL(&s_sws_mux);
        sws_bb_set_pp(ctx->pin_sws);
        sws_bb_send_byte(ctx->pin_sws, 0x5A, true, u1, u4);
        sws_bb_send_byte(ctx->pin_sws, (uint8_t)(cur_addr >> 16), false, u1, u4);
        sws_bb_send_byte(ctx->pin_sws, (uint8_t)(cur_addr >> 8), false, u1, u4);
        sws_bb_send_byte(ctx->pin_sws, (uint8_t)cur_addr, false, u1, u4);
        sws_bb_send_byte(ctx->pin_sws, 0x80, false, u1, u4); /* 0x80 = READ */
        sws_bb_set_od(ctx->pin_sws);
        ok = sws_bb_read_byte(ctx->pin_sws, out, u1, threshold,
                              (save_dbg || attempt > 0) ? (uint16_t *)ctx->debug_buf : NULL);
        sws_bb_set_pp(ctx->pin_sws);
        sws_bb_send_stop(ctx->pin_sws, u1, u4);
        sws_bb_set_od(ctx->pin_sws);
        portEXIT_CRITICAL(&s_sws_mux);
        if (!ok) {
            esp_rom_delay_us(20);
        }
    }
    return ok;
}

bool tlsr_sws_read_mem(tlsr_ctx_t *ctx, uint32_t addr, uint8_t *data, size_t len) {
    if (ctx == NULL || len == 0 || data == NULL || ctx->pin_sws < 0) return false;

    if (!s_pin_configured_bb) {
        tlsr_sws_uart_end();
        sws_bb_configure_od(ctx->pin_sws);
        s_pin_configured_bb = true;
    }

    const uint32_t mhz = cpu_mhz();
    const uint32_t u1 = mhz * 5;
    const uint32_t u4 = mhz * 20;
    const uint32_t threshold = mhz * 12;

    for (size_t i = 0; i < len; i++) {
        uint32_t cur_addr = addr + (uint32_t)i;
        uint8_t v1 = 0, v2 = 0;
        bool matched = false;
        for (int tries = 0; tries < 6 && !matched; tries++) {
            if (!sws_bb_read_one(ctx, cur_addr, &v1, u1, u4, threshold, i == 0 && tries == 0)) {
                continue;
            }
            if (!sws_bb_read_one(ctx, cur_addr, &v2, u1, u4, threshold, false)) {
                continue;
            }
            if (v1 == v2) {
                data[i] = v1;
                matched = true;
            }
        }
        if (!matched) return false;
        if ((i & 31) == 31) vTaskDelay(1);
    }

    return true;
}

bool tlsr_sws_write_mem(tlsr_ctx_t *ctx, uint32_t addr, const uint8_t *data, size_t len) {
    if (ctx == NULL || len == 0 || data == NULL || ctx->pin_sws < 0) return false;
    const uint32_t mhz = cpu_mhz();
    sws_bb_write_mem(ctx->pin_sws, addr, data, len, mhz * 5, mhz * 20);
    return true;
}

bool tlsr_sws_init_debug(tlsr_ctx_t *ctx, bool do_reset) {
    if (ctx == NULL || ctx->pin_sws < 0) return false;

    if (do_reset) {
        tlsr_sws_activate(ctx, 100, true);
    }
    tlsr_sws_uart_end();

    sws_bb_configure_od(ctx->pin_sws);
    s_pin_configured_bb = true;
    vTaskDelay(pdMS_TO_TICKS(5));

    const uint32_t mhz = cpu_mhz();
    uint8_t div30 = 30;
    sws_bb_write_mem(ctx->pin_sws, 0x00B2, &div30, 1, (mhz * 5) / 4, mhz * 5);
    vTaskDelay(pdMS_TO_TICKS(5));

    uint8_t b2_val = 0;
    if (tlsr_sws_read_mem(ctx, 0x00B2, &b2_val, 1) && b2_val == 30) {
        uint8_t cid[2] = {0};
        if (tlsr_sws_read_mem(ctx, 0x007E, cid, 2)) {
            ctx->chip_id = (uint16_t)(cid[0] | ((uint16_t)cid[1] << 8));
        }
        ctx->is_connected = true;
        return true;
    }

    return false;
}

bool tlsr_sws_attach_passive(tlsr_ctx_t *ctx) {
    if (ctx == NULL || ctx->pin_sws < 0) return false;

    tlsr_sws_uart_end();
    sws_bb_configure_od(ctx->pin_sws);
    s_pin_configured_bb = true;
    vTaskDelay(pdMS_TO_TICKS(2));

    const uint32_t mhz = cpu_mhz();
    uint8_t div = 127;
    sws_bb_write_mem(ctx->pin_sws, 0x00B2, &div, 1, mhz * 4, mhz * 16);
    esp_rom_delay_us(50);

    uint8_t b2_val = 0;
    if (tlsr_sws_read_mem(ctx, 0x00B2, &b2_val, 1) && b2_val == 127) {
        uint8_t cid[2] = {0};
        if (tlsr_sws_read_mem(ctx, 0x007E, cid, 2)) {
            ctx->chip_id = (uint16_t)(cid[0] | ((uint16_t)cid[1] << 8));
        }
        ctx->is_connected = true;
        return true;
    }
    return false;
}

bool tlsr_sws_halt(tlsr_ctx_t *ctx) {
    if (ctx == NULL || ctx->pin_sws < 0) return false;

    bool halted = false;
    if (tlsr_sws_is_halted(ctx, &halted) && halted) {
        return true;
    }

    const uint32_t mhz = cpu_mhz();
    const uint32_t u1 = (mhz * 5) / 4;
    const uint32_t u4 = mhz * 5;
    uint8_t div = 30;
    /* Non-destructive stall (0x06). NEVER write 0x05 here (resets PC to 0). */
    uint8_t stall = 0x06;
    sws_bb_write_mem(ctx->pin_sws, 0x00B2, &div, 1, u1, u4);
    sws_bb_write_mem(ctx->pin_sws, 0x0602, &stall, 1, u1, u4);
    sws_bb_write_mem(ctx->pin_sws, 0x00B2, &div, 1, u1, u4);
    return true;
}

bool tlsr_sws_is_halted(tlsr_ctx_t *ctx, bool *out_halted) {
    if (ctx == NULL || out_halted == NULL || ctx->pin_sws < 0) return false;

    uint8_t c02 = 0;
    if (tlsr_sws_read_mem(ctx, 0x0602, &c02, 1) && c02 == 0x06) {
        *out_halted = true;
        return true;
    }
    uint8_t b0 = 0, b1 = 0;
    tlsr_sws_read_mem(ctx, 0x0613, &b0, 1);
    tlsr_sws_read_mem(ctx, 0x0617, &b1, 1);
    *out_halted = ((b0 & 0x80) != 0) || ((b1 & 0x80) != 0);
    return true;
}

bool tlsr_sws_resume(tlsr_ctx_t *ctx, bool *out_was_reboot) {
    if (ctx == NULL || ctx->pin_sws < 0) return false;

    const uint32_t mhz = cpu_mhz();
    const uint32_t u1 = (mhz * 5) / 4;
    const uint32_t u4 = mhz * 5;

    uint8_t div = 30;
    sws_bb_write_mem(ctx->pin_sws, 0x00B2, &div, 1, u1, u4);

    /* Clear anchor comparator (slot 3) */
    uint32_t zero_anchor = 0;
    sws_bb_write_mem(ctx->pin_sws, 0x061C, (const uint8_t *)&zero_anchor, 4, u1, u4);

    /* Clear hit flags on all breakpoint slots */
    for (int slot = 0; slot < 4; slot++) {
        uint8_t ctrl = 0;
        if (tlsr_sws_read_mem(ctx, 0x0613 + (uint32_t)(slot * 4), &ctrl, 1)) {
            if (ctrl & 0x80) {
                uint8_t zero = 0x00;
                sws_bb_write_mem(ctx->pin_sws, 0x0613 + (uint32_t)(slot * 4), &zero, 1, u1, u4);
            }
        }
    }

    /* Release stall if halted via 0x06 -> write 0x08 (never 0x84/0x05) */
    uint8_t cpu_ctrl = 0;
    if (tlsr_sws_read_mem(ctx, 0x0602, &cpu_ctrl, 1)) {
        if (cpu_ctrl == 0x06 || (cpu_ctrl & 0x02)) {
            uint8_t run = 0x08;
            sws_bb_write_mem(ctx->pin_sws, 0x0602, &run, 1, u1, u4);
        }
    }

    if (out_was_reboot) *out_was_reboot = false;
    return true;
}

bool tlsr_sws_reboot(tlsr_ctx_t *ctx) {
    if (ctx == NULL || ctx->pin_sws < 0) return false;
    const uint32_t mhz = cpu_mhz();
    uint8_t rst = 0x20; /* FLD_PWDN_CTRL_REBOOT */
    sws_bb_write_mem(ctx->pin_sws, 0x006F, &rst, 1, (mhz * 5) / 4, mhz * 5);
    return true;
}

void tlsr_sws_hw_reset(tlsr_ctx_t *ctx, uint32_t low_ms) {
    if (ctx == NULL || ctx->pin_reset < 0) return;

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
        sws_bb_configure_od(ctx->pin_sws);
        s_pin_configured_bb = true;
    }
}

bool tlsr_sws_set_breakpoint(tlsr_ctx_t *ctx, uint8_t slot, uint32_t addr) {
    if (ctx == NULL || slot >= 4 || ctx->pin_sws < 0) return false;
    const uint32_t mhz = cpu_mhz();
    const uint32_t u1 = (mhz * 5) / 4;
    const uint32_t u4 = mhz * 5;

    uint8_t div = 30;
    sws_bb_write_mem(ctx->pin_sws, 0x00B2, &div, 1, u1, u4);

    uint8_t bp[4] = {
        (uint8_t)addr,
        (uint8_t)(addr >> 8),
        (uint8_t)(addr >> 16),
        0x01, /* Enable comparator */
    };
    sws_bb_write_mem(ctx->pin_sws, 0x0610 + (uint32_t)(slot * 4), bp, 4, u1, u4);

    uint8_t verify[4] = {0};
    if (!tlsr_sws_read_mem(ctx, 0x0610 + (uint32_t)(slot * 4), verify, 4)) return false;
    return (verify[0] == bp[0] && verify[1] == bp[1] && verify[2] == bp[2] &&
            (verify[3] & 0x01) == 0x01);
}

bool tlsr_sws_clear_breakpoint(tlsr_ctx_t *ctx, uint8_t slot) {
    if (ctx == NULL || slot >= 4 || ctx->pin_sws < 0) return false;
    const uint32_t mhz = cpu_mhz();
    const uint32_t u1 = (mhz * 5) / 4;
    const uint32_t u4 = mhz * 5;

    uint8_t div = 30;
    sws_bb_write_mem(ctx->pin_sws, 0x00B2, &div, 1, u1, u4);

    uint8_t zero = 0x00;
    sws_bb_write_mem(ctx->pin_sws, 0x0613 + (uint32_t)(slot * 4), &zero, 1, u1, u4);

    uint8_t verify = 0xFF;
    if (!tlsr_sws_read_mem(ctx, 0x0613 + (uint32_t)(slot * 4), &verify, 1)) return false;
    return (verify & 0x81) == 0x00;
}

bool tlsr_sws_read_breakpoint_status(tlsr_ctx_t *ctx, uint8_t *status_out18) {
    if (ctx == NULL || status_out18 == NULL) return false;
    if (!tlsr_sws_read_mem(ctx, 0x0602, &status_out18[0], 1)) return false;
    if (!tlsr_sws_read_mem(ctx, 0x0610, &status_out18[1], 16)) return false;
    status_out18[17] = 0;
    return true;
}

bool tlsr_sws_read_regs(tlsr_ctx_t *ctx, uint32_t *regs_out17) {
    if (ctx == NULL || regs_out17 == NULL) return false;
    return tlsr_sws_read_mem(ctx, 0x0680, (uint8_t *)regs_out17, 68);
}
