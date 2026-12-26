#pragma once

#include <stddef.h>
#include <stdint.h>

void usb_link_init(void);
int  usb_link_read(uint8_t *buf, size_t max_len, uint32_t timeout_ms);
int  usb_link_write(const uint8_t *buf, size_t len, uint32_t timeout_ms);
