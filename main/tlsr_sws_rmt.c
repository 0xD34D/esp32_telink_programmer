#include "tlsr_sws_rmt.h"

#include "driver/gpio.h"
#include "driver/rmt_rx.h"
#include "driver/rmt_tx.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include <string.h>

#define RMT_RES_HZ      10000000U /* 10 MHz = 100 ns/tick */
#define RMT_TX_MAX_DATA 128U
#define RMT_TX_SYM_CAP  ((6U + RMT_TX_MAX_DATA) * 10U)
#define RMT_RX_SYM_CAP  32U

static rmt_channel_handle_t s_tx = NULL;
static rmt_channel_handle_t s_rx = NULL;
static rmt_encoder_handle_t s_enc = NULL;
static SemaphoreHandle_t s_rx_sem = NULL;
static volatile size_t s_rx_count = 0;

static int s_pin = -1;
static uint16_t s_u1 = 50;      /* 5.0 us @ 10 MHz */
static uint16_t s_u4 = 200;     /* 20.0 us @ 10 MHz */
static uint16_t s_thresh = 120; /* 12.0 us @ 10 MHz */

static rmt_symbol_word_t s_tx_syms[RMT_TX_SYM_CAP];
static rmt_symbol_word_t s_rx_syms[RMT_RX_SYM_CAP];

static bool IRAM_ATTR rx_done_cb(rmt_channel_handle_t ch, const rmt_rx_done_event_data_t *edata, void *user) {
    (void)ch;
    (void)user;
    BaseType_t woken = pdFALSE;
    s_rx_count = edata->num_symbols;
    xSemaphoreGiveFromISR(s_rx_sem, &woken);
    return woken == pdTRUE;
}

static inline rmt_symbol_word_t make_bit(uint8_t bit, uint16_t u1, uint16_t u4) {
    rmt_symbol_word_t s;
    s.level0 = 0;
    s.duration0 = bit ? u4 : u1;
    s.level1 = 1;
    s.duration1 = bit ? u1 : u4;
    return s;
}

static size_t encode_byte(rmt_symbol_word_t *dst, uint8_t byte, bool is_first) {
    size_t n = 0;
    dst[n++] = make_bit(is_first ? 1 : 0, s_u1, s_u4);
    for (int i = 7; i >= 0; i--) {
        dst[n++] = make_bit((byte >> i) & 1U, s_u1, s_u4);
    }
    dst[n++] = make_bit(0, s_u1, s_u4);
    return n;
}

static bool rmt_tx_syms(const rmt_symbol_word_t *syms, size_t count) {
    rmt_transmit_config_t cfg = {
        .loop_count = 0,
        .flags.eot_level = 1,
    };
    if (rmt_transmit(s_tx, s_enc, syms, count * sizeof(rmt_symbol_word_t), &cfg) != ESP_OK) {
        return false;
    }
    return rmt_tx_wait_all_done(s_tx, 50) == ESP_OK;
}

static uint16_t sym_low_ticks(rmt_symbol_word_t s) {
    if (s.level0 == 0) return (uint16_t)s.duration0;
    if (s.level1 == 0) return (uint16_t)s.duration1;
    return 0;
}

static bool rmt_rx_one_byte(uint8_t *out, uint16_t *dbg_pulses) {
    rmt_receive_config_t rcfg = {
        .signal_range_min_ns = 300,
        .signal_range_max_ns = (uint32_t)s_u4 * 300U, /* 3 * u4 idle ends frame */
    };
    while (xSemaphoreTake(s_rx_sem, 0) == pdTRUE) {}
    s_rx_count = 0;
    if (rmt_receive(s_rx, s_rx_syms, sizeof(s_rx_syms), &rcfg) != ESP_OK) {
        return false;
    }

    rmt_symbol_word_t trig = {
        .level0 = 0,
        .duration0 = s_u1,
        .level1 = 1,
        .duration1 = s_u1,
    };
    if (!rmt_tx_syms(&trig, 1)) {
        return false;
    }

    if (xSemaphoreTake(s_rx_sem, pdMS_TO_TICKS(5)) != pdTRUE) {
        return false;
    }

    size_t n = s_rx_count;
    if (dbg_pulses) {
        memset(dbg_pulses, 0, 32);
        dbg_pulses[15] = (uint16_t)n;
        for (size_t i = 0; i < n && i < 14; i++) {
            dbg_pulses[i] = sym_low_ticks(s_rx_syms[i]);
        }
    }

    /* Index 0 is the looped-back trigger pulse; trailing symbols belong to stop. */
    size_t start = 0;
    if (n >= 10) {
        start = 1;
    } else if (n < 9) {
        return false;
    }

    uint8_t val = 0;
    for (int i = 0; i < 8; i++) {
        uint16_t low = sym_low_ticks(s_rx_syms[start + (size_t)i]);
        val <<= 1;
        if (low > s_thresh) {
            val |= 1;
        }
    }
    *out = val;
    return true;
}

void tlsr_sws_rmt_set_timing(uint16_t u1_ticks, uint16_t u4_ticks, uint16_t thresh_ticks) {
    s_u1 = u1_ticks;
    s_u4 = u4_ticks;
    s_thresh = thresh_ticks;
}

bool tlsr_sws_rmt_init(int pin, uint16_t u1_ticks, uint16_t u4_ticks, uint16_t thresh_ticks) {
    if (s_tx != NULL && s_pin == pin) {
        tlsr_sws_rmt_set_timing(u1_ticks, u4_ticks, thresh_ticks);
        return true;
    }
    tlsr_sws_rmt_deinit();

    s_u1 = u1_ticks;
    s_u4 = u4_ticks;
    s_thresh = thresh_ticks;
    s_pin = pin;

    if (!s_rx_sem) {
        s_rx_sem = xSemaphoreCreateBinary();
        if (!s_rx_sem) return false;
    }

    rmt_tx_channel_config_t tx_cfg = {
        .gpio_num = (gpio_num_t)pin,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = RMT_RES_HZ,
        .mem_block_symbols = 48,
        .trans_queue_depth = 4,
        .flags = {
            .io_od_mode = 1,
            .io_loop_back = 1,
        },
    };
    if (rmt_new_tx_channel(&tx_cfg, &s_tx) != ESP_OK) {
        tlsr_sws_rmt_deinit();
        return false;
    }

    rmt_rx_channel_config_t rx_cfg = {
        .gpio_num = (gpio_num_t)pin,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = RMT_RES_HZ,
        .mem_block_symbols = 48,
        .flags = {
            .invert_in = 0,
        },
    };
    if (rmt_new_rx_channel(&rx_cfg, &s_rx) != ESP_OK) {
        tlsr_sws_rmt_deinit();
        return false;
    }

    rmt_rx_event_callbacks_t cbs = {
        .on_recv_done = rx_done_cb,
    };
    if (rmt_rx_register_event_callbacks(s_rx, &cbs, NULL) != ESP_OK) {
        tlsr_sws_rmt_deinit();
        return false;
    }

    rmt_copy_encoder_config_t enc_cfg = {};
    if (rmt_new_copy_encoder(&enc_cfg, &s_enc) != ESP_OK) {
        tlsr_sws_rmt_deinit();
        return false;
    }

    gpio_pullup_en((gpio_num_t)pin);
    if (rmt_enable(s_tx) != ESP_OK || rmt_enable(s_rx) != ESP_OK) {
        tlsr_sws_rmt_deinit();
        return false;
    }
    return true;
}

void tlsr_sws_rmt_deinit(void) {
    if (s_rx) {
        rmt_disable(s_rx);
        rmt_del_channel(s_rx);
        s_rx = NULL;
    }
    if (s_tx) {
        rmt_disable(s_tx);
        rmt_del_channel(s_tx);
        s_tx = NULL;
    }
    if (s_enc) {
        rmt_del_encoder(s_enc);
        s_enc = NULL;
    }
    s_pin = -1;
}

bool tlsr_sws_rmt_write(uint32_t addr, const uint8_t *data, size_t len) {
    if (!s_tx || !data || len == 0) return false;
    size_t off = 0;
    while (off < len) {
        size_t chunk = len - off;
        if (chunk > RMT_TX_MAX_DATA) chunk = RMT_TX_MAX_DATA;
        uint32_t cur = addr + (uint32_t)off;

        size_t n = 0;
        n += encode_byte(&s_tx_syms[n], 0x5A, true);
        n += encode_byte(&s_tx_syms[n], (uint8_t)(cur >> 16), false);
        n += encode_byte(&s_tx_syms[n], (uint8_t)(cur >> 8), false);
        n += encode_byte(&s_tx_syms[n], (uint8_t)cur, false);
        n += encode_byte(&s_tx_syms[n], 0x00, false);
        for (size_t i = 0; i < chunk; i++) {
            n += encode_byte(&s_tx_syms[n], data[off + i], false);
        }
        n += encode_byte(&s_tx_syms[n], 0xFF, true);
        if (!rmt_tx_syms(s_tx_syms, n)) return false;
        off += chunk;
    }
    return true;
}

static bool send_read_hdr(uint32_t addr) {
    size_t n = 0;
    n += encode_byte(&s_tx_syms[n], 0x5A, true);
    n += encode_byte(&s_tx_syms[n], (uint8_t)(addr >> 16), false);
    n += encode_byte(&s_tx_syms[n], (uint8_t)(addr >> 8), false);
    n += encode_byte(&s_tx_syms[n], (uint8_t)addr, false);
    n += encode_byte(&s_tx_syms[n], 0x80, false);
    return rmt_tx_syms(s_tx_syms, n);
}

static bool send_stop(void) {
    size_t n = encode_byte(s_tx_syms, 0xFF, true);
    return rmt_tx_syms(s_tx_syms, n);
}

bool tlsr_sws_rmt_read(uint32_t addr, uint8_t *data, size_t len, uint16_t *dbg_pulses) {
    if (!s_tx || !s_rx || !data || len == 0) return false;
    for (size_t i = 0; i < len; i++) {
        if (!send_read_hdr(addr + (uint32_t)i)) return false;
        bool ok = rmt_rx_one_byte(&data[i], (i == 0) ? dbg_pulses : NULL);
        send_stop();
        if (!ok) return false;
    }
    return true;
}

bool tlsr_sws_rmt_read_burst(uint32_t addr, uint8_t *data, size_t len, uint16_t *dbg_pulses) {
    if (!s_tx || !s_rx || !data || len == 0) return false;
    if (!send_read_hdr(addr)) return false;
    bool ok = true;
    for (size_t i = 0; i < len; i++) {
        if (!rmt_rx_one_byte(&data[i], (i == 0) ? dbg_pulses : NULL)) {
            ok = false;
            break;
        }
    }
    send_stop();
    return ok;
}
