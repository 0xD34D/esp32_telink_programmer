#!/usr/bin/env python3
import argparse
import sys
import time
import serial

CMD_GET_VERSION = 1
CMD_SET_POWER   = 13
CMD_SELECT_TLSR = 63
CMD_SELECT_PORT = 70
CMD_READ_FLASH  = 81
CMD_SET_OFFSET  = 84
CMD_COMPLETE    = 88

CHIP_NAMES = {
    0x5316: "TLSR8266 / TLSR8666",
    0x5326: "TLSR8267 / TLSR8269",
    0x5328: "TLSR8258 / TLSR8251",
    0x5338: "TLSR8359 / TLSR8278",
    0x5562: "TLSR825x",
}


def to_byte(val: int, number: int = 4) -> bytes:
    return val.to_bytes(number, byteorder="big")


def send_esp_cmd(ser, cmd: int, data: bytes = b""):
    body = to_byte(cmd, 1) + to_byte(len(data), 4) + data
    crc = (0xAB34 + sum(body)) & 0xFFFF
    ser.write(b"AT" + body + to_byte(crc, 2))
    ser.flush()


class StreamReader:
    def __init__(self, ser):
        self.ser = ser
        self.buf = bytearray()

    def read_packet(self, timeout=2.0):
        t0 = time.time()
        while time.time() - t0 < timeout:
            avail = self.ser.in_waiting
            if avail > 0:
                chunk = self.ser.read(avail)
                if chunk:
                    self.buf.extend(chunk)
            else:
                b = self.ser.read(1)
                if b:
                    self.buf.extend(b)
                else:
                    time.sleep(0.002)
                    continue

            idx = self.buf.find(b"AT")
            if idx != -1:
                if idx > 0:
                    del self.buf[:idx]
                if len(self.buf) < 7:
                    continue
                cmd = self.buf[2]
                dlen = int.from_bytes(self.buf[3:7], "big")
                total_len = 7 + dlen + 2
                if len(self.buf) < total_len:
                    continue
                data = bytes(self.buf[7 : 7 + dlen])
                del self.buf[:total_len]
                return cmd, data
        return None, None


_reader = None


def wait_for_esp_response(ser, timeout=2.0):
    global _reader
    if _reader is None or _reader.ser != ser:
        _reader = StreamReader(ser)
    return _reader.read_packet(timeout=timeout)


def wait_for_expected_response(ser, expected_cmd, timeout=2.0):
    t0 = time.time()
    while time.time() - t0 < timeout:
        remaining = timeout - (time.time() - t0)
        if remaining <= 0:
            break
        cmd, data = wait_for_esp_response(ser, timeout=remaining)
        if cmd == expected_cmd or cmd == CMD_COMPLETE:
            return cmd, data
    return None, None


def parse_size(size_str: str) -> int:
    s = size_str.strip().lower()
    if s.endswith("k") or s.endswith("kb"):
        return int(float(s.rstrip("kb")) * 1024)
    if s.endswith("m") or s.endswith("mb"):
        return int(float(s.rstrip("mb")) * 1024 * 1024)
    return int(s, 0)


def main():
    parser = argparse.ArgumentParser(description="Telink TLSR825x Flash Dumper")
    parser.add_argument("--port", "-p", default="/dev/ttyACM0", help="Programmer serial port (default: /dev/ttyACM0)")
    parser.add_argument("--baud", "-b", type=int, default=230400, help="Serial baud rate (default: 230400)")
    parser.add_argument("--size", "-s", default="512k", help="Flash size to dump (e.g. 512k, 1M; default: 512k)")
    parser.add_argument("--offset", default="0", help="Starting flash offset in hex or dec (default: 0)")
    parser.add_argument("--output", "-o", default="firmware_dump.bin", help="Output binary path (default: firmware_dump.bin)")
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

    target_size = parse_size(args.size)
    start_offset = int(args.offset, 0)

    print(f"[*] Opening {args.port} at {args.baud} baud...")
    ser = serial.Serial(args.port, args.baud, timeout=0.05)
    ser.dtr = True
    ser.rts = True
    time.sleep(0.1)
    ser.reset_input_buffer()
    ser.reset_output_buffer()

    send_esp_cmd(ser, CMD_GET_VERSION)
    cmd, ans = wait_for_esp_response(ser, timeout=1.5)
    if cmd == CMD_GET_VERSION and ans:
        print(f"[+] Connected to programmer (version: {int.from_bytes(ans, 'big')})")
    else:
        print("[-] Could not communicate with programmer.")
        ser.close()
        sys.exit(1)

    send_esp_cmd(ser, CMD_SELECT_PORT, bytes([1]))
    wait_for_esp_response(ser, timeout=0.5)

    if not args.no_power_cycle:
        print("[*] Power cycling target...")
        send_esp_cmd(ser, CMD_SET_POWER, bytes([0]))
        wait_for_esp_response(ser, timeout=0.3)
        time.sleep(0.15)
        send_esp_cmd(ser, CMD_SET_POWER, bytes([1]))
        wait_for_esp_response(ser, timeout=0.3)
        time.sleep(0.1)

    if args.mode == "sws":
        print("[*] Connecting to target (mode=sws)...")
        send_esp_cmd(ser, CMD_SELECT_TLSR, bytes([1]))
    else:
        print(f"[*] Connecting to target (mode=uart, tx={tx_name}, rx={rx_name})...")
        send_esp_cmd(ser, CMD_SELECT_TLSR, bytes([0, tx_pins[tx_name], rx_pins[rx_name]]))
    cmd, ans = wait_for_esp_response(ser, timeout=5.0)
    if cmd != CMD_SELECT_TLSR or not ans or ans[0] != 1 or len(ans) < 7:
        print("[-] Failed to connect to target MCU.")
        ser.close()
        sys.exit(1)

    chip_id = ans[2] | (ans[3] << 8)
    jedec_id = (ans[4] << 16) | (ans[5] << 8) | ans[6]
    print(f"[+] Chip: {CHIP_NAMES.get(chip_id, f'0x{chip_id:04X}')} (ID: 0x{chip_id:04X}, JEDEC: 0x{jedec_id:06X})")

    print(f"[*] Dumping {target_size} bytes from 0x{start_offset:06X} to \"{args.output}\"...")
    bytes_read = 0
    t_start = time.time()

    if start_offset > 0:
        send_esp_cmd(ser, CMD_SET_OFFSET, to_byte(start_offset, 4))
        wait_for_expected_response(ser, CMD_SET_OFFSET, timeout=1.0)

    with open(args.output, "wb") as f:
        while bytes_read < target_size:
            chunk = None
            cmd = None
            current_addr = start_offset + bytes_read
            for retry in range(5):
                if retry > 0:
                    send_esp_cmd(ser, CMD_SET_OFFSET, to_byte(current_addr, 4))
                    wait_for_expected_response(ser, CMD_SET_OFFSET, timeout=1.0)
                send_esp_cmd(ser, CMD_READ_FLASH)
                cmd, chunk = wait_for_expected_response(ser, CMD_READ_FLASH, timeout=3.0)
                if cmd == CMD_COMPLETE:
                    break
                if cmd == CMD_READ_FLASH and chunk:
                    break
                time.sleep(0.02)

            if cmd == CMD_COMPLETE:
                print(f"\n[+] Reached end of flash at 0x{current_addr:06X}.")
                break
            if cmd != CMD_READ_FLASH or chunk is None:
                print(f"\n[-] Read failed at 0x{current_addr:06X} (cmd={cmd})")
                ser.close()
                sys.exit(1)

            f.write(chunk)
            bytes_read += len(chunk)
            pct = (bytes_read / target_size) * 100
            elapsed = time.time() - t_start
            speed = (bytes_read / 1024.0) / (elapsed if elapsed > 0 else 0.001)
            print(f"\rProgress: {bytes_read}/{target_size} bytes ({pct:.1f}%) [{speed:.1f} KB/s]", end="", flush=True)

    elapsed = time.time() - t_start
    print(f"\n[+] Dump completed ({bytes_read} bytes in {elapsed:.1f}s) -> {args.output}")
    try:
        send_esp_cmd(ser, CMD_COMPLETE)
        time.sleep(0.05)
    except Exception:
        pass
    ser.close()


if __name__ == "__main__":
    main()
