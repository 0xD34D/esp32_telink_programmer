#include "tlsr_flasher.h"
#include "board_cfg.h"
#include "tlsr_floader.h"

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

bool tlsr_flasher_begin(tlsr_ctx_t *ctx) {
    ctx->is_connected = false;
    ctx->chip_erased = false;
    ctx->debug_len = 0;

    tlsr_sws_activate(ctx, 500, true);

    tlsr_sws_uart_write1(ctx, 0x0602, 0x05);
    vTaskDelay(pdMS_TO_TICKS(20));

    tlsr_sws_uart_write1(ctx, 0x00B2, 127);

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

    const size_t total = sizeof(TLSR_FLOADER);
    for (size_t offset = 0; offset < total; offset += 256) {
        size_t chunk = (total - offset >= 256) ? 256 : (total - offset);
        tlsr_sws_uart_write(ctx, FLOADER_ADDR + (uint32_t)offset,
                            TLSR_FLOADER + offset, chunk);
    }

    tlsr_sws_uart_write1(ctx, 0x0602, 0x88);
    vTaskDelay(pdMS_TO_TICKS(100));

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

void tlsr_flasher_end(tlsr_ctx_t *ctx) {
    tlsr_sws_uart_end();
    ctx->is_connected = false;
    ctx->chip_erased = false;
}

bool tlsr_flasher_read(tlsr_ctx_t *ctx, uint32_t offset, uint8_t *out, size_t len) {
    if (!ctx->is_connected) return false;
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
    uint8_t req[4] = {CMD_EAF, 0, 0, 0};
    put_addr(req + 1, 0);
    uint8_t rep[6];
    bool ok = floader_cmd(ctx, req, 4, rep, 6, 8000) && rep[0] == CMD_EAF;
    if (ok) {
        ctx->chip_erased = true;
    }
    return ok;
}
