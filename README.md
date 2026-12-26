# esp32_telink_programmer

ESP-IDF firmware for flashing, dumping, and SWS debugging Telink TLSR825x MCUs.

## Pins

Configure via `idf.py menuconfig` under **Telink Programmer Configuration** (`-1` disables optional pins):

| Option | Default | Purpose |
|---|---:|---|
| `SWS_PIN` | `10` | Target SWS |
| `TXD_PIN` | `21` | ESP32 TX -> Target RX |
| `RXD_PIN` | `20` | Target TX -> ESP32 RX |
| `RST_PIN` | `9` | Target reset (active low) |
| `PWR_PIN_0`..`3` | `2, -1, -1, -1` | Optional target power GPIOs |
| `LED_PIN` | `8` | ESP32 status LED |
| `LED_ACTIVE_LOW` | `y` | Invert LED polarity |
| `TLSR_READ_ONLY` | `n` | Disable flash write and erase |
| `IDLE_TIMEOUT_MS` | `5000` | Session idle timeout |

Host transport is automatic: USB-Serial-JTAG when supported (C3/S3), UART0 otherwise (S2). Console logging is disabled by default so it does not corrupt the binary protocol stream.

## Build & Flash

```bash
idf.py set-target <TARGET>
idf.py menuconfig
idf.py -p <PORT> build flash
```

## Host Scripts

See [scripts/README.md](scripts/README.md) for usage and `requirements.txt`.

## Features

- SWS activation (230400) and SRAM floader upload (1,000,000 baud UART)
- Flash read, write, sector erase, and chip erase
- Bit-banged SWS debug: passive attach, halt/resume, reboot, HW reset, 4 breakpoints, registers, memory R/W
- UART passthrough
