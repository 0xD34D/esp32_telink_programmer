#include "tlsr_flasher.h"
#include "board_cfg.h"
#include "tlsr_floader.h"
#include "tlsr_sws_floader.h"
#include "tlsr_sws_rmt.h"

#include "driver/uart.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <string.h>

#define FLOADER_ADDR    0x40000U

#define CMD_VER         0x00
#define CMD_RBF         0x01
#define CMD_WBF         0x02
#define CMD_EFS         0x03
#define CMD_EAF         0x04
#define CMD_JDC         0x05

#define FLASH_SECTOR    4096U
#define WRITE_CHUNK     1024U

#define MB_BASE         0x041000U
#define MB_CMD_OFFSET   0U
#define MB_ST_OFFSET    1U
#define MB_CRC_OFFSET   2U
#define MB_ADDR_OFFSET  4U
#define MB_LEN_OFFSET   8U
#define MB_DATA_OFFSET  12U

#define MB_CMD_IDLE     0x00
#define MB_CMD_READ     0x01
#define MB_CMD_WRITE    0x02
#define MB_CMD_ERASE_S  0x03
#define MB_CMD_ERASE_A  0x04
#define MB_CMD_JEDEC    0x05
#define MB_CMD_VER      0x06

#define MB_ST_BUSY      0x01
#define MB_ST_OK        0x02
#define MB_ST_CRC_ERR   0xFE

static uint16_t modbus_crc16(const uint8_t *d, size_t n) {
    uint16_t crc = 0xFFFF;
    while (n--) {
        crc ^= *d++;
        for (int i = 0; i < 8; i++) {
            crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ 0xA001) : (uint16_t)(crc >> 1);
        }
    }
    return crc;
}

static void put_addr(uint8_t *p, uint32_t off) {
    p[0] = (uint8_t)(off & 0xFF);
    p[1] = (uint8_t)((off >> 8) & 0xFF);
    p[2] = (uint8_t)((off >> 16) & 0xFF);
}

static bool floader_cmd(tlsr_ctx_t *ctx, const uint8_t *body, size_t body_len,
                        uint8_t *reply, size_t reply_len, uint32_t timeout_ms) {
    static uint8_t frame[WRITE_CHUNK + 8];
    if (body_len + 2 > sizeof(frame)) return false;

    memcpy(frame, body, body_len);
    uint16_t c = modbus_crc16(body, body_len);
    frame[body_len] = (uint8_t)c;
    frame[body_len + 1] = (uint8_t)(c >> 8);

    uart_flush_input(TLSR_TARGET_UART);
    uart_write_bytes(TLSR_TARGET_UART, frame, body_len + 2);
    uart_wait_tx_done(TLSR_TARGET_UART, pdMS_TO_TICKS(500));

    size_t got = 0;
    int64_t deadline = esp_timer_get_time() + ((int64_t)timeout_ms * 1000LL);
    while (got < reply_len && esp_timer_get_time() < deadline) {
        int n = uart_read_bytes(TLSR_TARGET_UART, reply + got, reply_len - got, pdMS_TO_TICKS(10));
        if (n > 0) {
            got += (size_t)n;
        }
    }

    if (got != reply_len) {
        ctx->debug_buf[0] = (uint8_t)got;
        ctx->debug_buf[1] = 0xAA;
        size_t copy_n = (got > 30) ? 30 : got;
        if (copy_n > 0) memcpy(ctx->debug_buf + 2, reply, copy_n);
        ctx->debug_len = 2 + copy_n;
        return false;
    }

    uint16_t expected = (uint16_t)(reply[reply_len - 2] | ((uint16_t)reply[reply_len - 1] << 8));
    uint16_t actual = modbus_crc16(reply, reply_len - 2);
    if (actual != expected) {
        ctx->debug_buf[0] = (uint8_t)got;
        ctx->debug_buf[1] = 0xBB;
        ctx->debug_buf[2] = (uint8_t)actual;
        ctx->debug_buf[3] = (uint8_t)(actual >> 8);
        ctx->debug_buf[4] = (uint8_t)expected;
        ctx->debug_buf[5] = (uint8_t)(expected >> 8);
        ctx->debug_len = 6;
        return false;
    }

    return true;
}

static bool floader_version(tlsr_ctx_t *ctx, uint16_t *chip_id_out, uint8_t *ver_out) {
    const uint8_t req[4] = {CMD_VER, 0, 0, 0};
    uint8_t rep[6];
    if (!floader_cmd(ctx, req, 4, rep, 6, 1000) || rep[0] != CMD_VER) return false;
    *ver_out = rep[1];
    *chip_id_out = (uint16_t)(rep[2] | ((uint16_t)rep[3] << 8));
    return *chip_id_out != 0x0000;
}

static bool floader_jedec(tlsr_ctx_t *ctx, uint32_t *jedec_out) {
    const uint8_t req[4] = {CMD_JDC, 0, 0, 0};
    uint8_t rep[6];
    if (!floader_cmd(ctx, req, 4, rep, 6, 1000) || rep[0] != CMD_JDC) return false;
    *jedec_out = ((uint32_t)rep[1] << 16) | ((uint32_t)rep[2] << 8) | rep[3];
    return true;
}

void tlsr_flasher_init(tlsr_ctx_t *ctx, int8_t sws_pin, int8_t txd_pin,
                       int8_t rxd_pin, int8_t reset_pin) {
    memset(ctx, 0, sizeof(*ctx));
    ctx->pin_sws = sws_pin;
    ctx->pin_txd = txd_pin;
    ctx->pin_rxd = rxd_pin;
    ctx->pin_reset = reset_pin;
    ctx->chip_id = 0x5328;
    ctx->version = 1;
    ctx->jedec_id = 0x144051;
    ctx->flash_size = 512 * 1024;
}

static uint16_t mb_cmd_crc(uint8_t cmd, uint32_t addr, uint32_t len, const uint8_t *data, size_t data_len) {
    uint8_t hdr[9];
    hdr[0] = cmd;
    hdr[1] = (uint8_t)addr;
    hdr[2] = (uint8_t)(addr >> 8);
    hdr[3] = (uint8_t)(addr >> 16);
    hdr[4] = (uint8_t)(addr >> 24);
    hdr[5] = (uint8_t)len;
    hdr[6] = (uint8_t)(len >> 8);
    hdr[7] = (uint8_t)(len >> 16);
    hdr[8] = (uint8_t)(len >> 24);
    uint16_t crc = modbus_crc16(hdr, sizeof(hdr));
    if (data && data_len > 0) {
        while (data_len--) {
            crc ^= *data++;
            for (int i = 0; i < 8; i++) {
                crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ 0xA001) : (uint16_t)(crc >> 1);
            }
        }
    }
    return crc;
}

static bool mb_exec(tlsr_ctx_t *ctx, uint8_t cmd, uint32_t addr, uint32_t len,
                    const uint8_t *wr_data, uint32_t timeout_ms) {
    size_t wr_len = (cmd == MB_CMD_WRITE && wr_data) ? (size_t)len : 0;
    uint16_t crc = mb_cmd_crc(cmd, addr, len, wr_data, wr_len);

    for (int retry = 0; retry < 5; retry++) {
        uint8_t hdr[12];
        hdr[0] = MB_CMD_IDLE;
        hdr[1] = MB_ST_BUSY;
        hdr[2] = (uint8_t)crc;
        hdr[3] = (uint8_t)(crc >> 8);
        hdr[4] = (uint8_t)addr;
        hdr[5] = (uint8_t)(addr >> 8);
        hdr[6] = (uint8_t)(addr >> 16);
        hdr[7] = (uint8_t)(addr >> 24);
        hdr[8] = (uint8_t)len;
        hdr[9] = (uint8_t)(len >> 8);
        hdr[10] = (uint8_t)(len >> 16);
        hdr[11] = (uint8_t)(len >> 24);

        if (wr_len > 0) {
            tlsr_sws_rmt_write(MB_BASE + MB_DATA_OFFSET, wr_data, wr_len);
        }
        tlsr_sws_rmt_write(MB_BASE, hdr, sizeof(hdr));
        tlsr_sws_rmt_write(MB_BASE + MB_CMD_OFFSET, &cmd, 1);

        int64_t deadline = esp_timer_get_time() + ((int64_t)timeout_ms * 1000LL);
        while (esp_timer_get_time() < deadline) {
            uint8_t cs[2] = {0xFF, 0x00};
            if (tlsr_sws_rmt_read(MB_BASE + MB_CMD_OFFSET, cs, 2, NULL) && cs[0] == MB_CMD_IDLE) {
                if (cs[1] == MB_ST_OK) return true;
                if (cs[1] == MB_ST_CRC_ERR) break;
                if (cs[1] == 0xFF) return false;
            }
            esp_rom_delay_us(200);
        }
    }
    return false;
}

static bool mb_read_data_checked(tlsr_ctx_t *ctx, uint8_t *out, size_t len) {
    (void)ctx;
    uint8_t crc_buf[2];
    for (int retry = 0; retry < 4; retry++) {
        if (retry > 0) vTaskDelay(1);
        if (!tlsr_sws_rmt_read(MB_BASE + MB_CRC_OFFSET, crc_buf, 2, NULL)) continue;
        uint16_t expected = (uint16_t)(crc_buf[0] | ((uint16_t)crc_buf[1] << 8));
        if (tlsr_sws_rmt_read_burst(MB_BASE + MB_DATA_OFFSET, out, len, NULL) &&
            modbus_crc16(out, len) == expected) {
            return true;
        }
        if (tlsr_sws_rmt_read(MB_BASE + MB_DATA_OFFSET, out, len, NULL) &&
            modbus_crc16(out, len) == expected) {
            return true;
        }
    }
    return false;
}

static void sws_unlock_flash(tlsr_ctx_t *ctx) {
    /* Clear SPI flash block-protect bits (BP0..BP3) */
    tlsr_sws_uart_write1(ctx, 0x000D, 0x01);
    tlsr_sws_uart_write1(ctx, 0x000D, 0x00);
    tlsr_sws_uart_write1(ctx, 0x000C, 0x06); /* WREN */
    tlsr_sws_uart_write1(ctx, 0x000D, 0x01);
    esp_rom_delay_us(20);
    tlsr_sws_uart_write1(ctx, 0x000D, 0x00);
    tlsr_sws_uart_write1(ctx, 0x000C, 0x01); /* WRSR */
    tlsr_sws_uart_write1(ctx, 0x000C, 0x00);
    tlsr_sws_uart_write1(ctx, 0x000C, 0x00);
    tlsr_sws_uart_write1(ctx, 0x000D, 0x01);
    vTaskDelay(pdMS_TO_TICKS(20));
}

#define B85_PIN_PA0     0x00U
#define B85_PIN_PB1     0x09U

typedef struct {
    uint8_t  id;
    uint8_t  group;     /* 0=A, 1=B, 2=C, 3=D */
    uint8_t  bit;
    uint8_t  is_tx;
    uint16_t mux_reg;
    uint8_t  mux_val;
    uint8_t  pull_areg;
} b85_uart_pin_t;

static const b85_uart_pin_t B85_UART_PINS[] = {
    /* TX pins */
    { 0x02, 0, 2, 1, 0x05A8, 0x10, 0x0E }, /* PA2 */
    { 0x09, 1, 1, 1, 0x05AA, 0x04, 0x10 }, /* PB1 (default) */
    { 0x12, 2, 2, 1, 0x05AC, 0x10, 0x12 }, /* PC2 */
    { 0x18, 3, 0, 1, 0x05AE, 0x02, 0x14 }, /* PD0 */
    { 0x1B, 3, 3, 1, 0x05AE, 0x80, 0x14 }, /* PD3 */
    { 0x1F, 3, 7, 1, 0x05AF, 0x80, 0x15 }, /* PD7 */
    /* RX pins */
    { 0x00, 0, 0, 0, 0x05A8, 0x02, 0x0E }, /* PA0 (default) */
    { 0x08, 1, 0, 0, 0x05AA, 0x01, 0x10 }, /* PB0 */
    { 0x0F, 1, 7, 0, 0x05AB, 0x80, 0x11 }, /* PB7 */
    { 0x13, 2, 3, 0, 0x05AC, 0x40, 0x12 }, /* PC3 */
    { 0x15, 2, 5, 0, 0x05AD, 0x04, 0x13 }, /* PC5 */
    { 0x1E, 3, 6, 0, 0x05AF, 0x10, 0x15 }, /* PD6 */
};

static const b85_uart_pin_t *find_b85_pin(uint8_t id, uint8_t is_tx) {
    for (size_t i = 0; i < sizeof(B85_UART_PINS) / sizeof(B85_UART_PINS[0]); i++) {
        if (B85_UART_PINS[i].id == id && B85_UART_PINS[i].is_tx == is_tx) {
            return &B85_UART_PINS[i];
        }
    }
    return NULL;
}

static bool rmt_ana_read(uint8_t addr, uint8_t *out) {
    uint8_t cmd[2] = {0x40, 0x00};
    tlsr_sws_rmt_write(0x00B8, &addr, 1);
    tlsr_sws_rmt_write(0x00BA, &cmd[0], 1);
    esp_rom_delay_us(50);
    bool ok = tlsr_sws_rmt_read(0x00B9, out, 1, NULL);
    tlsr_sws_rmt_write(0x00BA, &cmd[1], 1);
    return ok;
}

static void rmt_ana_write(uint8_t addr, uint8_t val) {
    uint8_t buf[2] = {addr, val};
    uint8_t cmd[2] = {0x60, 0x00};
    tlsr_sws_rmt_write(0x00B8, buf, 2);
    tlsr_sws_rmt_write(0x00BA, &cmd[0], 1);
    esp_rom_delay_us(50);
    tlsr_sws_rmt_write(0x00BA, &cmd[1], 1);
}

static void rmt_set_pin_uart(const b85_uart_pin_t *p) {
    uint8_t mask = (uint8_t)(1U << p->bit);
    uint8_t v = 0;

    if (p->group == 0 || p->group == 3) {
        uint16_t ie_reg = (p->group == 0) ? 0x0581 : 0x0599;
        if (tlsr_sws_rmt_read(ie_reg, &v, 1, NULL)) {
            v |= mask;
            tlsr_sws_rmt_write(ie_reg, &v, 1);
        }
    } else {
        uint8_t ie_areg = (p->group == 1) ? 0xBD : 0xC0;
        if (rmt_ana_read(ie_areg, &v)) {
            rmt_ana_write(ie_areg, (uint8_t)(v | mask));
        }
    }

    uint8_t shift = (uint8_t)((p->bit & 3U) * 2U);
    if (rmt_ana_read(p->pull_areg, &v)) {
        v = (uint8_t)((v & ~(0x03U << shift)) | (0x03U << shift)); /* 10K pull-up */
        rmt_ana_write(p->pull_areg, v);
    }

    if (tlsr_sws_rmt_read(p->mux_reg, &v, 1, NULL)) {
        v = (uint8_t)((v & ~(0x03U << shift)) | p->mux_val);
        tlsr_sws_rmt_write(p->mux_reg, &v, 1);
    }

    uint16_t gpio_reg = (uint16_t)(0x0586U + (p->group * 8U));
    if (tlsr_sws_rmt_read(gpio_reg, &v, 1, NULL)) {
        v &= (uint8_t)~mask;
        tlsr_sws_rmt_write(gpio_reg, &v, 1);
    }
}

static void rmt_release_pin_gpio(const b85_uart_pin_t *p) {
    uint8_t mask = (uint8_t)(1U << p->bit);
    uint8_t v = 0;
    uint16_t gpio_reg = (uint16_t)(0x0586U + (p->group * 8U));
    if (tlsr_sws_rmt_read(gpio_reg, &v, 1, NULL)) {
        v |= mask;
        tlsr_sws_rmt_write(gpio_reg, &v, 1);
    }
}

static bool rmt_remap_uart_pins(tlsr_ctx_t *ctx, const b85_uart_pin_t *tx, const b85_uart_pin_t *rx) {
    tlsr_sws_uart_end();
    if (!tlsr_sws_rmt_init(ctx->pin_sws, 50, 200, 120)) {
        return false;
    }
    if (tx->id != B85_PIN_PB1) {
        rmt_release_pin_gpio(find_b85_pin(B85_PIN_PB1, 1));
    }
    if (rx->id != B85_PIN_PA0) {
        rmt_release_pin_gpio(find_b85_pin(B85_PIN_PA0, 0));
    }
    rmt_set_pin_uart(tx);
    rmt_set_pin_uart(rx);
    tlsr_sws_rmt_deinit();
    return true;
}

bool tlsr_flasher_begin(tlsr_ctx_t *ctx) {
    return tlsr_flasher_begin_uart_pins(ctx, B85_PIN_PB1, B85_PIN_PA0);
}

bool tlsr_flasher_begin_uart_pins(tlsr_ctx_t *ctx, uint8_t tx_pin_id, uint8_t rx_pin_id) {
    ctx->is_connected = false;
    ctx->chip_erased = false;
    ctx->sws_only = false;
    ctx->debug_len = 0;

    const b85_uart_pin_t *tx = find_b85_pin(tx_pin_id, 1);
    const b85_uart_pin_t *rx = find_b85_pin(rx_pin_id, 0);
    if (!tx || !rx) {
        ctx->debug_buf[0] = 0xE4;
        ctx->debug_len = 1;
        return false;
    }

    tlsr_sws_activate(ctx, 500, true);
    tlsr_sws_uart_write1(ctx, 0x0602, 0x05);
    vTaskDelay(pdMS_TO_TICKS(20));
    tlsr_sws_uart_write1(ctx, 0x00B2, 127);

    sws_unlock_flash(ctx);

    const size_t total = sizeof(TLSR_FLOADER);
    for (size_t offset = 0; offset < total; offset += 256) {
        size_t chunk = (total - offset >= 256) ? 256 : (total - offset);
        tlsr_sws_uart_write(ctx, FLOADER_ADDR + (uint32_t)offset,
                            TLSR_FLOADER + offset, chunk);
    }

    tlsr_sws_uart_write1(ctx, 0x0602, 0x88);
    vTaskDelay(pdMS_TO_TICKS(100));

    if (tx->id != B85_PIN_PB1 || rx->id != B85_PIN_PA0) {
        if (!rmt_remap_uart_pins(ctx, tx, rx)) {
            ctx->debug_buf[0] = 0xE5;
            ctx->debug_len = 1;
            return false;
        }
    }

    tlsr_sws_port_for_module(ctx);
    vTaskDelay(pdMS_TO_TICKS(100));

    for (int attempt = 0; attempt < 10; attempt++) {
        if (floader_version(ctx, &ctx->chip_id, &ctx->version)) {
            floader_jedec(ctx, &ctx->jedec_id);
            if (ctx->jedec_id != 0 && ctx->jedec_id != 0xFFFFFF) {
                uint8_t size_exp = (uint8_t)ctx->jedec_id;
                if (size_exp >= 18 && size_exp <= 25) {
                    ctx->flash_size = 1UL << size_exp;
                }
            }
            ctx->is_connected = true;
            return true;
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }

    return false;
}

bool tlsr_flasher_begin_sws(tlsr_ctx_t *ctx) {
    ctx->is_connected = false;
    ctx->chip_erased = false;
    ctx->sws_only = true;
    ctx->debug_len = 0;

    tlsr_sws_activate(ctx, 500, true);
    tlsr_sws_uart_write1(ctx, 0x0602, 0x05);
    vTaskDelay(pdMS_TO_TICKS(20));
    tlsr_sws_uart_write1(ctx, 0x00B2, 127);

    sws_unlock_flash(ctx);

    const size_t total = sizeof(TLSR_SWS_FLOADER);
    for (size_t offset = 0; offset < total; offset += 256) {
        size_t chunk = (total - offset >= 256) ? 256 : (total - offset);
        tlsr_sws_uart_write(ctx, FLOADER_ADDR + (uint32_t)offset,
                            TLSR_SWS_FLOADER + offset, chunk);
    }

    uint8_t zero_hdr[12] = {0};
    tlsr_sws_uart_write(ctx, MB_BASE, zero_hdr, sizeof(zero_hdr));
    tlsr_sws_uart_write1(ctx, 0x0602, 0x88);
    vTaskDelay(pdMS_TO_TICKS(50));

    tlsr_sws_uart_end();
    if (!tlsr_sws_rmt_init(ctx->pin_sws, 50, 200, 120)) {
        ctx->debug_buf[0] = 0xE0;
        ctx->debug_len = 1;
        return false;
    }
    uint8_t div = 60;
    tlsr_sws_rmt_write(0x00B2, &div, 1);
    tlsr_sws_rmt_set_timing(25, 100, 75);
    uint8_t b2_val = 0;
    if (!tlsr_sws_rmt_read(0x00B2, &b2_val, 1, (uint16_t *)(ctx->debug_buf + 2)) || b2_val != 60) {
        ctx->debug_buf[0] = 0xE1;
        ctx->debug_buf[1] = b2_val;
        ctx->debug_len = 34;
        return false;
    }

    if (!mb_exec(ctx, MB_CMD_VER, 0, 0, NULL, 500)) {
        ctx->debug_buf[0] = 0xE2;
        ctx->debug_len = 1;
        return false;
    }
    uint8_t ver_buf[3] = {0};
    if (!mb_read_data_checked(ctx, ver_buf, 3)) {
        ctx->debug_buf[0] = 0xE3;
        ctx->debug_len = 1;
        return false;
    }
    ctx->version = ver_buf[0];
    ctx->chip_id = (uint16_t)(ver_buf[1] | ((uint16_t)ver_buf[2] << 8));

    if (mb_exec(ctx, MB_CMD_JEDEC, 0, 0, NULL, 500)) {
        uint8_t jbuf[3] = {0};
        if (mb_read_data_checked(ctx, jbuf, 3)) {
            ctx->jedec_id = ((uint32_t)jbuf[0] << 16) | ((uint32_t)jbuf[1] << 8) | jbuf[2];
            if (ctx->jedec_id != 0 && ctx->jedec_id != 0xFFFFFF) {
                uint8_t size_exp = (uint8_t)ctx->jedec_id;
                if (size_exp >= 18 && size_exp <= 25) {
                    ctx->flash_size = 1UL << size_exp;
                }
            }
        }
    }

    ctx->is_connected = true;
    return true;
}

void tlsr_flasher_end(tlsr_ctx_t *ctx) {
    tlsr_sws_rmt_deinit();
    tlsr_sws_uart_end();
    ctx->is_connected = false;
    ctx->chip_erased = false;
    ctx->sws_only = false;
}

bool tlsr_flasher_read(tlsr_ctx_t *ctx, uint32_t offset, uint8_t *out, size_t len) {
    if (!ctx->is_connected || len > WRITE_CHUNK) return false;
    if (ctx->sws_only) {
        if (!mb_exec(ctx, MB_CMD_READ, offset, (uint32_t)len, NULL, 1000)) return false;
        return mb_read_data_checked(ctx, out, len);
    }
    static uint8_t rep[WRITE_CHUNK + 8];
    if (len + 6 > sizeof(rep)) return false;

    uint8_t req[6] = {CMD_RBF, 0, 0, 0, (uint8_t)len, (uint8_t)(len >> 8)};
    put_addr(req + 1, offset);
    if (!floader_cmd(ctx, req, 6, rep, len + 6, 1000) || rep[0] != CMD_RBF) {
        return false;
    }
    memcpy(out, rep + 4, len);
    return true;
}

bool tlsr_flasher_erase_sector(tlsr_ctx_t *ctx, uint32_t offset) {
    if (!ctx->is_connected) return false;
    if (ctx->sws_only) {
        return mb_exec(ctx, MB_CMD_ERASE_S, offset & ~(uint32_t)(FLASH_SECTOR - 1), 0, NULL, 2000);
    }
    uint8_t req[4] = {CMD_EFS, 0, 0, 0};
    put_addr(req + 1, offset & ~(uint32_t)(FLASH_SECTOR - 1));
    uint8_t rep[6];
    for (int retry = 0; retry < 3; retry++) {
        if (floader_cmd(ctx, req, 4, rep, 6, 2000) && rep[0] == CMD_EFS) {
            return true;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    return false;
}

bool tlsr_flasher_write(tlsr_ctx_t *ctx, uint32_t offset, const uint8_t *data, size_t len) {
    if (!ctx->is_connected || len > WRITE_CHUNK) return false;
    if (!ctx->chip_erased && (offset % FLASH_SECTOR) == 0) {
        if (!tlsr_flasher_erase_sector(ctx, offset)) return false;
    }
    if (ctx->sws_only) {
        return mb_exec(ctx, MB_CMD_WRITE, offset, (uint32_t)len, data, 1000);
    }
    static uint8_t req[WRITE_CHUNK + 4];
    req[0] = CMD_WBF;
    put_addr(req + 1, offset);
    memcpy(req + 4, data, len);

    uint8_t rep[6];
    for (int retry = 0; retry < 3; retry++) {
        if (floader_cmd(ctx, req, len + 4, rep, 6, 1000)) {
            if (rep[0] == CMD_WBF) return true;
            ctx->debug_buf[0] = rep[0];
            ctx->debug_buf[1] = 0xCC;
            ctx->debug_len = 2;
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    return false;
}

bool tlsr_flasher_erase_all(tlsr_ctx_t *ctx) {
    if (!ctx->is_connected) return false;
    bool ok;
    if (ctx->sws_only) {
        ok = mb_exec(ctx, MB_CMD_ERASE_A, 0, 0, NULL, 8000);
    } else {
        uint8_t req[4] = {CMD_EAF, 0, 0, 0};
        put_addr(req + 1, 0);
        uint8_t rep[6];
        ok = floader_cmd(ctx, req, 4, rep, 6, 8000) && rep[0] == CMD_EAF;
    }
    if (ok) {
        ctx->chip_erased = true;
    }
    return ok;
}
