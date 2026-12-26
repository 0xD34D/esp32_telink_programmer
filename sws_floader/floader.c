#include <stdint.h>

#define REG8(addr)          (*(volatile uint8_t *)(addr))
#define REG16(addr)         (*(volatile uint16_t *)(addr))
#define REG32(addr)         (*(volatile uint32_t *)(addr))

#define reg_mspi_data       REG8(0x80000C)
#define reg_mspi_ctrl       REG8(0x80000D)
#define reg_chip_id_lo      REG8(0x80007E)
#define reg_chip_id_hi      REG8(0x80007F)
#define reg_tmr_ctrl        REG8(0x800622)
#define reg_irq_en          REG8(0x800643)

#define FLASH_CMD_WREN      0x06
#define FLASH_CMD_RDSR      0x05
#define FLASH_CMD_READ      0x03
#define FLASH_CMD_PP        0x02
#define FLASH_CMD_SE        0x20
#define FLASH_CMD_CE        0xC7
#define FLASH_CMD_RDID      0x9F

#define MB_BASE             0x00841000U
#define MB_CMD              REG8(MB_BASE + 0)
#define MB_STATUS           REG8(MB_BASE + 1)
#define MB_CRC              REG16(MB_BASE + 2)
#define MB_ADDR             REG32(MB_BASE + 4)
#define MB_LEN              REG32(MB_BASE + 8)
#define MB_DATA             ((uint8_t *)(MB_BASE + 12))

#define MB_CMD_IDLE         0x00
#define MB_CMD_READ         0x01
#define MB_CMD_WRITE        0x02
#define MB_CMD_ERASE_SEC    0x03
#define MB_CMD_ERASE_ALL    0x04
#define MB_CMD_JEDEC        0x05
#define MB_CMD_VER          0x06

#define MB_ST_READY         0x00
#define MB_ST_BUSY          0x01
#define MB_ST_OK            0x02
#define MB_ST_CRC_ERR       0xFE
#define MB_ST_ERR           0xFF

#define MAX_CHUNK           1024U

static void delay_loops(uint32_t n) {
    while (n--) {
        __asm__ __volatile__("tnop");
    }
}

static inline void mspi_wait(void) {
    while (reg_mspi_ctrl & 0x80) {}
}

static inline void mspi_high(void) {
    reg_mspi_ctrl = 0x01;
}

static inline void mspi_low(void) {
    reg_mspi_ctrl = 0x00;
}

static inline void mspi_write(uint8_t v) {
    reg_mspi_data = v;
    mspi_wait();
}

static inline uint8_t mspi_read_byte(void) {
    reg_mspi_data = 0x00;
    mspi_wait();
    return reg_mspi_data;
}

static void flash_cmd_addr(uint8_t cmd, uint32_t addr) {
    mspi_high();
    delay_loops(8);
    mspi_low();
    mspi_write(cmd);
    mspi_write((uint8_t)(addr >> 16));
    mspi_write((uint8_t)(addr >> 8));
    mspi_write((uint8_t)addr);
}

static void flash_wren(void) {
    mspi_high();
    delay_loops(8);
    mspi_low();
    mspi_write(FLASH_CMD_WREN);
    mspi_high();
}

static void flash_wait_busy(void) {
    delay_loops(100);
    mspi_high();
    delay_loops(8);
    mspi_low();
    mspi_write(FLASH_CMD_RDSR);
    for (uint32_t i = 0; i < 10000000U; i++) {
        if ((mspi_read_byte() & 0x01) == 0) {
            break;
        }
    }
    mspi_high();
}

static void flash_read(uint32_t addr, uint8_t *out, uint32_t len) {
    flash_cmd_addr(FLASH_CMD_READ, addr);
    mspi_write(0x00);
    reg_mspi_ctrl = 0x0A;
    mspi_wait();
    while (len--) {
        *out++ = reg_mspi_data;
        mspi_wait();
    }
    mspi_high();
}

static void flash_write_bytes(uint32_t addr, const uint8_t *data, uint32_t len) {
    while (len > 0) {
        uint32_t page_rem = 256U - (addr & 0xFFU);
        uint32_t n = (len > page_rem) ? page_rem : len;
        flash_wren();
        flash_cmd_addr(FLASH_CMD_PP, addr);
        for (uint32_t i = 0; i < n; i++) {
            mspi_write(data[i]);
        }
        mspi_high();
        flash_wait_busy();
        addr += n;
        data += n;
        len -= n;
    }
}

static void flash_erase_sector(uint32_t addr) {
    flash_wren();
    flash_cmd_addr(FLASH_CMD_SE, addr & ~0xFFFU);
    mspi_high();
    flash_wait_busy();
}

static void flash_erase_chip(void) {
    flash_wren();
    mspi_high();
    delay_loops(8);
    mspi_low();
    mspi_write(FLASH_CMD_CE);
    mspi_high();
    flash_wait_busy();
}

static void flash_read_jedec(uint8_t *out3) {
    mspi_high();
    delay_loops(8);
    mspi_low();
    mspi_write(FLASH_CMD_RDID);
    out3[0] = mspi_read_byte();
    out3[1] = mspi_read_byte();
    out3[2] = mspi_read_byte();
    mspi_high();
}

static uint16_t crc16_update(uint16_t crc, const uint8_t *d, uint32_t n) {
    while (n--) {
        crc ^= *d++;
        for (uint8_t i = 0; i < 8; i++) {
            crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ 0xA001U) : (uint16_t)(crc >> 1);
        }
    }
    return crc;
}

static uint16_t mb_calc_cmd_crc(uint8_t cmd, uint32_t addr, uint32_t len, const uint8_t *data, uint32_t data_len) {
    uint16_t crc = 0xFFFFU;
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
    crc = crc16_update(crc, hdr, 9);
    if (data && data_len > 0) {
        crc = crc16_update(crc, data, data_len);
    }
    return crc;
}

void sws_floader_main(void) {
    reg_irq_en = 0x00;
    reg_tmr_ctrl &= (uint8_t)~0x80;

    MB_CMD = MB_CMD_IDLE;
    MB_STATUS = MB_ST_READY;

    for (;;) {
        uint8_t cmd = MB_CMD;
        if (cmd == MB_CMD_IDLE) {
            continue;
        }
        MB_STATUS = MB_ST_BUSY;
        uint16_t req_crc = MB_CRC;
        uint32_t addr = MB_ADDR;
        uint32_t len = MB_LEN;
        uint32_t in_len = (cmd == MB_CMD_WRITE && len <= MAX_CHUNK) ? len : 0;
        if (mb_calc_cmd_crc(cmd, addr, len, MB_DATA, in_len) != req_crc) {
            MB_CMD = MB_CMD_IDLE;
            MB_STATUS = MB_ST_CRC_ERR;
            continue;
        }

        uint8_t st = MB_ST_OK;
        uint32_t out_len = 0;

        switch (cmd) {
            case MB_CMD_VER:
                MB_DATA[0] = 1;
                MB_DATA[1] = reg_chip_id_lo;
                MB_DATA[2] = reg_chip_id_hi;
                out_len = 3;
                break;

            case MB_CMD_JEDEC:
                flash_read_jedec(MB_DATA);
                out_len = 3;
                break;

            case MB_CMD_READ:
                if (len > MAX_CHUNK) {
                    st = MB_ST_ERR;
                } else {
                    flash_read(addr, MB_DATA, len);
                    out_len = len;
                }
                break;

            case MB_CMD_WRITE:
                if (len > MAX_CHUNK) {
                    st = MB_ST_ERR;
                } else {
                    flash_write_bytes(addr, MB_DATA, len);
                }
                break;

            case MB_CMD_ERASE_SEC:
                flash_erase_sector(addr);
                break;

            case MB_CMD_ERASE_ALL:
                flash_erase_chip();
                break;

            default:
                st = MB_ST_ERR;
                break;
        }

        if (out_len > 0) {
            MB_CRC = crc16_update(0xFFFFU, MB_DATA, out_len);
        }
        MB_CMD = MB_CMD_IDLE;
        MB_STATUS = st;
    }
}
