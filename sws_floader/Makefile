TC32_BIN ?=
ifeq ($(TC32_BIN),)
CC       := tc32-elf-gcc
LD       := tc32-elf-ld
OBJCOPY  := tc32-elf-objcopy
SIZE     := tc32-elf-size
else
CC       := $(TC32_BIN)/tc32-elf-gcc
LD       := $(TC32_BIN)/tc32-elf-ld
OBJCOPY  := $(TC32_BIN)/tc32-elf-objcopy
SIZE     := $(TC32_BIN)/tc32-elf-size
endif

CFLAGS   := -Os -Wall -Wextra -std=gnu99 -ffunction-sections -fdata-sections -fshort-enums -fno-jump-tables
LDFLAGS  := -T floader.ld --gc-sections -nostdlib

OBJS     := floader_asm.o floader.o

all: ../main/tlsr_sws_floader.h

floader_asm.o: floader.S
	$(CC) $(CFLAGS) -c -o $@ $<

floader.o: floader.c
	$(CC) $(CFLAGS) -c -o $@ $<

floader.elf: $(OBJS) floader.ld
	$(LD) $(LDFLAGS) -o $@ $(OBJS)
	$(SIZE) $@

floader.bin: floader.elf
	$(OBJCOPY) -O binary $< $@

../main/tlsr_sws_floader.h: floader.bin
	python3 -c 'import pathlib; d = pathlib.Path("floader.bin").read_bytes(); \
lines = ["// Auto-generated from sws_floader/floader.c (SWS mailbox loader)", "#pragma once", "#include <stdint.h>", "", "static const uint8_t TLSR_SWS_FLOADER[] = {"]; \
lines += ["    " + ", ".join(f"0x{b:02x}" for b in d[i:i+12]) + "," for i in range(0, len(d), 12)]; \
lines += ["};", "", "static const uint32_t TLSR_SWS_FLOADER_LEN = sizeof(TLSR_SWS_FLOADER);", ""]; \
pathlib.Path("../main/tlsr_sws_floader.h").write_text("\n".join(lines))'

clean:
	rm -f $(OBJS) floader.elf floader.bin
