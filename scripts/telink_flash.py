#!/usr/bin/env python3
import argparse
import os
import sys
import time
import serial

CMD_GET_VERSION   = 1
CMD_SET_POWER     = 13
CMD_ERASE_ALL     = 28
CMD_SELECT_TLSR   = 63
CMD_SELECT_PORT   = 70
CMD_WRITE_FLASH   = 83
CMD_SET_OFFSET    = 84
CMD_TLSR_HW_RESET = 110

CHUNK_SIZE = 1024
_rx_buf = bytearray()


def to_byte(val: int, number: int = 4) -> bytes:
    return val.to_bytes(number, byteorder="big")


def send_esp_cmd(ser, cmd: int, data: bytes = b""):
    body = to_byte(cmd, 1) + to_byte(len(data), 4) + data
    crc = (0xAB34 + sum(body)) & 0xFFFF
    ser.write(b"AT" + body + to_byte(crc, 2))
    ser.flush()


def wait_for_esp_response(ser, timeout=2.0):
    t0 = time.time()
    while time.time() - t0 < timeout:
        avail = ser.in_waiting
        if avail > 0:
            chunk = ser.read(avail)
            if chunk:
                _rx_buf.extend(chunk)
        else:
            b = ser.read(1)
            if b:
                _rx_buf.extend(b)
            else:
                continue

        idx = _rx_buf.find(b"AT")
        if idx == -1:
            if len(_rx_buf) > 1:
                del _rx_buf[:-1]
            continue
        if idx > 0:
            del _rx_buf[:idx]
        if len(_rx_buf) < 7:
            continue
        cmd = _rx_buf[2]
        dlen = int.from_bytes(_rx_buf[3:7], "big")
        total_len = 7 + dlen + 2
        if len(_rx_buf) < total_len:
            continue
        data = bytes(_rx_buf[7 : 7 + dlen])
        del _rx_buf[:total_len]
        return cmd, data
    return None, None


def main():
    parser = argparse.ArgumentParser(description="Telink TLSR825x Flash Writer")
    parser.add_argument("file", help="Binary file to write to flash")
    parser.add_argument("--port", "-p", default="/dev/ttyACM0", help="Programmer serial port (default: /dev/ttyACM0)")
    parser.add_argument("--baud", "-b", type=int, default=230400, help="Serial baud rate (default: 230400)")
    parser.add_argument("--offset", default="0", help="Starting flash offset in hex or dec (default: 0)")
    parser.add_argument("--chunk-size", type=int, default=CHUNK_SIZE, help=f"Write chunk size, 1..1024 (default: {CHUNK_SIZE})")
    parser.add_argument("--chip-erase", action="store_true", help="Erase entire flash once before writing (requires --offset 0)")
    parser.add_argument("--mode", choices=["uart", "sws"], default="uart", help="Transport mode: uart (default, 1M baud) or sws (SWS-only mailbox)")
    parser.add_argument("--target-tx", default="PB1", help="Target UART TX pin (PA2,PB1,PC2,PD0,PD3,PD7; default: PB1)")
    parser.add_argument("--target-rx", default="PA0", help="Target UART RX pin (PA0,PB0,PB7,PC3,PC5,PD6; default: PA0)")
    parser.add_argument("--no-power-cycle", action="store_true", help="Skip target power cycling")
    args = parser.parse_args()

    tx_pins = {"PA2": 0x02, "PB1": 0x09, "PC2": 0x12, "PD0": 0x18, "PD3": 0x1B, "PD7": 0x1F}
    rx_pins = {"PA0": 0x00, "PB0": 0x08, "PB7": 0x0F, "PC3": 0x13, "PC5": 0x15, "PD6": 0x1E}
    tx_name = args.target_tx.upper()
    rx_name = args.target_rx.upper()
    if tx_name not in tx_pins:
        print(f"[-] Invalid --target-tx '{args.target_tx}'. Valid: {', '.join(tx_pins)}")
        sys.exit(1)
    if rx_name not in rx_pins:
        print(f"[-] Invalid --target-rx '{args.target_rx}'. Valid: {', '.join(rx_pins)}")
        sys.exit(1)

    if not (1 <= args.chunk_size <= 1024):
        print(f"[-] Error: --chunk-size must be between 1 and 1024 (got {args.chunk_size})")
        sys.exit(1)

    start_offset = int(args.offset, 0)
    if args.chip_erase and start_offset != 0:
        print("[-] Error: --chip-erase can only be used with --offset 0")
        sys.exit(1)

    if not os.path.exists(args.file):
        print(f"[-] Error: File not found: {args.file}")
        sys.exit(1)

    with open(args.file, "rb") as f:
        fw_data = f.read()
    total_size = len(fw_data)
    print(f'[*] Loaded "{args.file}": {total_size} bytes ({total_size // 1024} KB)')

    print(f"[*] Opening {args.port} at {args.baud} baud...")
    try:
        ser = serial.Serial(args.port, args.baud, timeout=1.0)
    except Exception as e:
        print(f"[-] Could not open {args.port}: {e}")
        sys.exit(1)

    ser.dtr = False
    ser.rts = True
    time.sleep(0.08)
    ser.rts = False
    ser.dtr = True
    time.sleep(0.4)
    ser.reset_input_buffer()
    ser.reset_output_buffer()
    _rx_buf.clear()

    send_esp_cmd(ser, CMD_GET_VERSION)
    cmd, ans = wait_for_esp_response(ser, timeout=1.5)
    if cmd == CMD_GET_VERSION and ans:
        print(f"[+] Connected to programmer (version: {int.from_bytes(ans, 'big')})")
    else:
        print("[-] Could not communicate with programmer.")
        ser.close()
        sys.exit(1)

    send_esp_cmd(ser, CMD_SELECT_PORT, bytes([1]))
    time.sleep(0.05)

    if not args.no_power_cycle:
        print("[*] Power cycling target...")
        send_esp_cmd(ser, CMD_SET_POWER, bytes([0]))
        wait_for_esp_response(ser, timeout=0.5)
        time.sleep(0.15)
        send_esp_cmd(ser, CMD_SET_POWER, bytes([1]))
        wait_for_esp_response(ser, timeout=0.5)
        time.sleep(0.1)

    if args.mode == "sws":
        print("[*] Connecting to target (mode=sws)...")
        send_esp_cmd(ser, CMD_SELECT_TLSR, bytes([1]))
    else:
        print(f"[*] Connecting to target (mode=uart, tx={tx_name}, rx={rx_name})...")
        send_esp_cmd(ser, CMD_SELECT_TLSR, bytes([0, tx_pins[tx_name], rx_pins[rx_name]]))
    cmd, ans = wait_for_esp_response(ser, timeout=15.0)
    if cmd != CMD_SELECT_TLSR or not ans or ans[0] != 1 or len(ans) < 7:
        print("[-] Failed to connect to target MCU.")
        if args.mode == "sws":
            print("[-] Check SWS, RST, 3.3V, and GND wiring.")
        else:
            print(f"[-] Check SWS, RST, TX ({tx_name}), RX ({rx_name}), 3.3V, and GND wiring.")
        ser.close()
        sys.exit(1)

    chip_id = ans[2] | (ans[3] << 8)
    jedec_id = (ans[4] << 16) | (ans[5] << 8) | ans[6]
    print(f"[+] Chip ID: 0x{chip_id:04X}, Flash JEDEC ID: 0x{jedec_id:06X}")

    if start_offset != 0:
        send_esp_cmd(ser, CMD_SET_OFFSET, to_byte(start_offset, 4))
        cmd, ans = wait_for_esp_response(ser, timeout=1.0)
        if cmd != CMD_SET_OFFSET:
            print(f"[-] Failed to set start offset: cmd={cmd}")
            ser.close()
            sys.exit(1)

    if args.chip_erase:
        print("[*] Erasing flash...")
        t_erase = time.time()
        send_esp_cmd(ser, CMD_ERASE_ALL)
        cmd, ans = wait_for_esp_response(ser, timeout=10.0)
        if cmd != CMD_ERASE_ALL:
            print(f"[-] Chip erase failed: cmd={cmd}, ans={ans.hex() if ans else None}")
            ser.close()
            sys.exit(1)
        print(f"[+] Chip erase done in {time.time() - t_erase:.2f}s")

    print(f"[*] Writing {total_size} bytes at 0x{start_offset:06X} (chunk={args.chunk_size} B)...")
    bytes_written = 0
    t_start = time.time()

    for offset in range(0, total_size, args.chunk_size):
        chunk = fw_data[offset : offset + args.chunk_size]
        target_addr = start_offset + offset
        success = False
        for attempt in range(3):
            if attempt > 0:
                time.sleep(1.05)
                ser.reset_input_buffer()
                _rx_buf.clear()
                send_esp_cmd(ser, CMD_SET_OFFSET, to_byte(target_addr, 4))
                wait_for_esp_response(ser, timeout=1.0)
            send_esp_cmd(ser, CMD_WRITE_FLASH, chunk)
            cmd, ans = wait_for_esp_response(ser, timeout=4.0)
            if cmd == CMD_WRITE_FLASH:
                success = True
                break

        if not success:
            print(f"\n[-] Write failed at 0x{target_addr:06X}, cmd={cmd}, ans={ans.hex() if ans else None}")
            ser.close()
            sys.exit(1)

        bytes_written += len(chunk)
        pct = (bytes_written / total_size) * 100
        elapsed = time.time() - t_start
        speed = (bytes_written / 1024.0) / (elapsed if elapsed > 0 else 0.001)
        print(f"\rWriting: {bytes_written}/{total_size} bytes ({pct:.1f}%) [0x{target_addr:06X}] [{speed:.1f} KB/s]", end="", flush=True)

    elapsed = time.time() - t_start
    print(f"\n[+] Write completed in {elapsed:.1f}s ({total_size / 1024 / elapsed:.1f} KB/s)")

    send_esp_cmd(ser, CMD_SET_POWER, bytes([1]))
    wait_for_esp_response(ser, timeout=0.5)
    send_esp_cmd(ser, CMD_TLSR_HW_RESET)
    wait_for_esp_response(ser, timeout=1.0)
    print("[+] Target reset and SWS bus released.")
    ser.close()


if __name__ == "__main__":
    main()
