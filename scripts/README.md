# Host Scripts

Install dependencies:

```bash
pip install -r requirements.txt
```

## `telink_flash.py`

Write a binary image to target flash.

```bash
python3 telink_flash.py -p <PORT> firmware.bin
python3 telink_flash.py -p <PORT> --target-tx PC2 --target-rx PC3 firmware.bin
python3 telink_flash.py -p <PORT> --mode sws firmware.bin
python3 telink_flash.py -p <PORT> --chip-erase firmware.bin
python3 telink_flash.py -p <PORT> --offset 0x10000 app.bin
```

Options: `--port/-p`, `--baud/-b`, `--mode {uart,sws}` (default `uart`), `--target-tx` (`PA2,PB1,PC2,PD0,PD3,PD7`, default `PB1`), `--target-rx` (`PA0,PB0,PB7,PC3,PC5,PD6`, default `PA0`), `--offset`, `--chunk-size` (1–1024, default 1024), `--chip-erase` (offset 0 only), `--no-power-cycle`.

## `telink_dump.py`

Read target flash to a file.

```bash
python3 telink_dump.py -p <PORT> -s 512k -o dump.bin
python3 telink_dump.py -p <PORT> --target-tx PC2 --target-rx PC3 -s 512k -o dump.bin
python3 telink_dump.py -p <PORT> --mode sws -s 512k -o dump.bin
python3 telink_dump.py -p <PORT> --offset 0x10000 -s 64k -o part.bin
```

Options: `--port/-p`, `--baud/-b`, `--mode {uart,sws}` (default `uart`), `--target-tx` (`PA2,PB1,PC2,PD0,PD3,PD7`, default `PB1`), `--target-rx` (`PA0,PB0,PB7,PC3,PC5,PD6`, default `PA0`), `--size/-s` (default `512k`), `--offset`, `--output/-o`, `--no-power-cycle`.

## `telink_sws_debug.py`

Active and passive SWS hardware debugger (CLI or REPL).

```bash
# Passive attach + RAM read (does not reset or halt)
python3 telink_sws_debug.py --port <PORT> attach
python3 telink_sws_debug.py --port <PORT> rd 0x840000 64

# Reset, halt, inspect registers, set breakpoint
python3 telink_sws_debug.py --port <PORT> init
python3 telink_sws_debug.py --port <PORT> bp 0 0x010000
python3 telink_sws_debug.py --port <PORT> run_until 0x010000 --timeout 5

# Interactive REPL
python3 telink_sws_debug.py --port <PORT> repl
```

Subcommands: `init`, `attach`, `halt`, `resume`, `is_halted`, `regs`, `status`, `bp`, `clr`, `run_until`, `rd [--reconfirm]`, `wr`, `repl`.
