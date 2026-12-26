#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

bool tlsr_sws_rmt_init(int pin, uint16_t u1_ticks, uint16_t u4_ticks, uint16_t thresh_ticks);
void tlsr_sws_rmt_deinit(void);
void tlsr_sws_rmt_set_timing(uint16_t u1_ticks, uint16_t u4_ticks, uint16_t thresh_ticks);

bool tlsr_sws_rmt_write(uint32_t addr, const uint8_t *data, size_t len);
bool tlsr_sws_rmt_read(uint32_t addr, uint8_t *data, size_t len, uint16_t *dbg_pulses);
bool tlsr_sws_rmt_read_burst(uint32_t addr, uint8_t *data, size_t len, uint16_t *dbg_pulses);
