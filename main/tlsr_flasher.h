#pragma once

#include "tlsr_sws.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

void tlsr_flasher_init(tlsr_ctx_t *ctx, int8_t sws_pin, int8_t txd_pin,
                       int8_t rxd_pin, int8_t reset_pin);
bool tlsr_flasher_begin(tlsr_ctx_t *ctx);
bool tlsr_flasher_begin_uart_pins(tlsr_ctx_t *ctx, uint8_t tx_pin_id, uint8_t rx_pin_id);
bool tlsr_flasher_begin_sws(tlsr_ctx_t *ctx);
void tlsr_flasher_end(tlsr_ctx_t *ctx);

bool tlsr_flasher_read(tlsr_ctx_t *ctx, uint32_t offset, uint8_t *out, size_t len);
bool tlsr_flasher_write(tlsr_ctx_t *ctx, uint32_t offset, const uint8_t *data, size_t len);
bool tlsr_flasher_erase_sector(tlsr_ctx_t *ctx, uint32_t offset);
bool tlsr_flasher_erase_all(tlsr_ctx_t *ctx);
