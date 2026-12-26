#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define TLSR_SWS_BAUD      230400
#define TLSR_FAST_BAUD     1000000

typedef struct {
    int8_t   pin_sws;
    int8_t   pin_txd;
    int8_t   pin_rxd;
    int8_t   pin_reset;
    uint16_t chip_id;
    uint8_t  version;
    uint32_t jedec_id;
    uint32_t flash_size;
    bool     is_connected;
    bool     chip_erased;
    bool     sws_only;
    uint8_t  debug_buf[64];
    size_t   debug_len;
} tlsr_ctx_t;

void tlsr_sws_port_for_load(const tlsr_ctx_t *ctx);
void tlsr_sws_port_for_module(const tlsr_ctx_t *ctx);
void tlsr_sws_uart_passthrough(uint32_t baud, int8_t pin_rxd, int8_t pin_txd);
void tlsr_sws_uart_end(void);
void tlsr_sws_uart_write(const tlsr_ctx_t *ctx, uint32_t addr, const uint8_t *data, size_t n);
void tlsr_sws_uart_write1(const tlsr_ctx_t *ctx, uint32_t addr, uint8_t val);
void tlsr_sws_activate(const tlsr_ctx_t *ctx, uint32_t activate_ms, bool power_cycle);

bool tlsr_sws_read_mem(tlsr_ctx_t *ctx, uint32_t addr, uint8_t *data, size_t len);
bool tlsr_sws_write_mem(tlsr_ctx_t *ctx, uint32_t addr, const uint8_t *data, size_t len);
bool tlsr_sws_init_debug(tlsr_ctx_t *ctx, bool do_reset);
bool tlsr_sws_attach_passive(tlsr_ctx_t *ctx);
bool tlsr_sws_halt(tlsr_ctx_t *ctx);
bool tlsr_sws_is_halted(tlsr_ctx_t *ctx, bool *out_halted);
bool tlsr_sws_resume(tlsr_ctx_t *ctx, bool *out_was_reboot);
bool tlsr_sws_reboot(tlsr_ctx_t *ctx);
void tlsr_sws_hw_reset(tlsr_ctx_t *ctx, uint32_t low_ms);
bool tlsr_sws_set_breakpoint(tlsr_ctx_t *ctx, uint8_t slot, uint32_t addr);
bool tlsr_sws_clear_breakpoint(tlsr_ctx_t *ctx, uint8_t slot);
bool tlsr_sws_read_breakpoint_status(tlsr_ctx_t *ctx, uint8_t *status_out18);
bool tlsr_sws_read_regs(tlsr_ctx_t *ctx, uint32_t *regs_out17);
