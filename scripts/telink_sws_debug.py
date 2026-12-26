#!/usr/bin/env python3
import argparse
import struct
import sys
import time
import serial

CMD_GET_VERSION             = 1
CMD_SET_POWER               = 13
CMD_SELECT_PORT             = 70
CMD_TLSR_SWS_INIT           = 100
CMD_TLSR_SWS_WRITE          = 101
CMD_TLSR_SWS_READ           = 102
CMD_TLSR_BKPT_SET           = 103
CMD_TLSR_BKPT_CLR           = 104
CMD_TLSR_BKPT_STATUS        = 105
CMD_TLSR_CPU_HALT           = 106
CMD_TLSR_CPU_RESUME         = 107
CMD_TLSR_CPU_REGS           = 108
CMD_TLSR_REBOOT             = 109
CMD_TLSR_HW_RESET           = 110
CMD_TLSR_SWS_ATTACH_PASSIVE = 111
CMD_TLSR_SWS_IS_HALTED      = 112

REG_NAMES = [f"R{i}" for i in range(13)] + ["SP", "LR", "PC", "CPSR"]


class TelinkSWSDebugger:
    def __init__(self, port="/dev/ttyACM0", baud=230400, timeout=1.0):
        self.port = port
        self.baud = baud
        self.timeout = timeout
        self.ser = None

    def connect(self, reset_target=False):
        if self.ser is None or not self.ser.is_open:
            self.ser = serial.Serial(self.port, self.baud, timeout=self.timeout)
            if reset_target:
                self.ser.dtr = False
                self.ser.rts = True
                time.sleep(0.08)
                self.ser.rts = False
                self.ser.dtr = True
                time.sleep(0.4)
            else:
                self.ser.rts = False
                self.ser.dtr = True
            self.ser.reset_input_buffer()

    def close(self):
        if self.ser and self.ser.is_open:
            self.ser.close()
            self.ser = None

    def _send_cmd(self, cmd, data=b""):
        self.connect()
        len_bytes = struct.pack(">I", len(data))
        crc = (0xAB34 + cmd + sum(len_bytes) + sum(data)) & 0xFFFF
        self.ser.write(b"AT" + bytes([cmd]) + len_bytes + data + struct.pack(">H", crc))
        self.ser.flush()

    def _read_exact(self, n, timeout=1.0):
        buf = bytearray()
        t0 = time.time()
        while len(buf) < n and time.time() - t0 < timeout:
            chunk = self.ser.read(n - len(buf))
            if chunk:
                buf.extend(chunk)
            else:
                time.sleep(0.005)
        return bytes(buf)

    def _read_resp(self, expected_cmd=None, timeout=None):
        self.connect()
        tout = timeout if timeout is not None else self.timeout
        t0 = time.time()
        sync = bytearray(2)
        while time.time() - t0 < tout:
            while time.time() - t0 < tout:
                b = self.ser.read(1)
                if not b:
                    continue
                sync[0] = sync[1]
                sync[1] = b[0]
                if sync == b"AT":
                    break
            else:
                return None, None
            hdr = self._read_exact(5, timeout=tout)
            if len(hdr) < 5:
                return None, None
            cmd = hdr[0]
            length = struct.unpack(">I", hdr[1:5])[0]
            data = self._read_exact(length, timeout=tout)
            self._read_exact(2, timeout=tout)
            if expected_cmd is None or cmd == expected_cmd:
                return cmd, data
        return None, None

    def get_flasher_version(self):
        self._send_cmd(CMD_GET_VERSION)
        _, data = self._read_resp(expected_cmd=CMD_GET_VERSION)
        if data and len(data) >= 4:
            return struct.unpack(">I", data[:4])[0]
        return None

    def init_debug(self, no_reset=False):
        self.connect(reset_target=not no_reset)
        self._send_cmd(CMD_SELECT_PORT, bytes([1]))
        self._read_resp(timeout=0.2)
        if not no_reset:
            self._send_cmd(CMD_SET_POWER, bytes([1]))
            self._read_resp(timeout=0.2)
        self._send_cmd(CMD_TLSR_SWS_INIT, bytes([1 if no_reset else 0]))
        _, data = self._read_resp(expected_cmd=CMD_TLSR_SWS_INIT, timeout=2.0)
        if data and len(data) >= 3 and data[0] == 1:
            return True, struct.unpack("<H", data[1:3])[0]
        return False, 0

    def attach_passive(self):
        self.connect(reset_target=False)
        self._send_cmd(CMD_TLSR_SWS_ATTACH_PASSIVE)
        _, data = self._read_resp(expected_cmd=CMD_TLSR_SWS_ATTACH_PASSIVE, timeout=2.0)
        if data and len(data) >= 3 and data[0] == 1:
            return True, struct.unpack("<H", data[1:3])[0]
        return False, 0

    def is_halted(self):
        self._send_cmd(CMD_TLSR_SWS_IS_HALTED)
        _, data = self._read_resp(expected_cmd=CMD_TLSR_SWS_IS_HALTED, timeout=1.0)
        if data and len(data) >= 2 and data[0] == 1:
            return True, data[1] == 1
        return False, False

    def halt(self):
        self._send_cmd(CMD_TLSR_CPU_HALT)
        _, data = self._read_resp(expected_cmd=CMD_TLSR_CPU_HALT)
        return bool(data and data[0] == 1)

    def resume(self):
        self._send_cmd(CMD_TLSR_CPU_RESUME)
        _, data = self._read_resp(expected_cmd=CMD_TLSR_CPU_RESUME)
        ok = bool(data and len(data) >= 1 and data[0] == 1)
        was_reboot = bool(data and len(data) >= 2 and data[1] == 1)
        return ok, was_reboot

    def hw_reset(self, low_ms=50):
        self._send_cmd(CMD_TLSR_HW_RESET, struct.pack("<I", low_ms))
        _, data = self._read_resp(expected_cmd=CMD_TLSR_HW_RESET)
        return bool(data and data[0] == 1)

    def reboot(self):
        self._send_cmd(CMD_TLSR_REBOOT)
        _, data = self._read_resp(expected_cmd=CMD_TLSR_REBOOT)
        return bool(data and data[0] == 1)

    def set_breakpoint(self, slot, addr):
        if not (0 <= slot <= 3):
            raise ValueError("Breakpoint slot must be 0..3")
        self._send_cmd(CMD_TLSR_BKPT_SET, struct.pack("<BI", slot, addr))
        _, data = self._read_resp(expected_cmd=CMD_TLSR_BKPT_SET)
        return bool(data and data[0] == 1)

    def clear_breakpoint(self, slot):
        if not (0 <= slot <= 3):
            raise ValueError("Breakpoint slot must be 0..3")
        self._send_cmd(CMD_TLSR_BKPT_CLR, bytes([slot]))
        _, data = self._read_resp(expected_cmd=CMD_TLSR_BKPT_CLR)
        return bool(data and data[0] == 1)

    def get_status(self):
        self._send_cmd(CMD_TLSR_BKPT_STATUS)
        _, data = self._read_resp(expected_cmd=CMD_TLSR_BKPT_STATUS)
        if not data or len(data) < 17:
            bp_data = self.read_mem(0x0610, 8)
            if not bp_data or len(bp_data) < 8:
                return None
            halt_data = self.read_mem(0x0602, 1)
            halt_byte = halt_data[0] if halt_data else 0
            data = bytes([halt_byte]) + bp_data
        halt_byte = data[0]
        breakpoints = []
        # TLSR8258 has 2 hardware breakpoint comparators (0x0610, 0x0614)
        for slot in range(2):
            offset = 1 + slot * 4
            addr = struct.unpack("<I", data[offset : offset + 4])[0] & 0x00FFFFFF
            ctrl = data[offset + 3]
            breakpoints.append({
                "slot": slot,
                "addr": addr,
                "enabled": bool(ctrl & 0x01),
                "hit": bool(ctrl & 0x80),
                "ctrl_raw": ctrl,
            })
        return {
            "halted": (halt_byte == 0x05) or any(bp["hit"] for bp in breakpoints),
            "status_raw": halt_byte,
            "breakpoints": breakpoints,
        }

    def read_regs(self):
        if not self.write_mem(0x00B2, bytes([30])):
            return None
        self._send_cmd(CMD_TLSR_CPU_REGS)
        _, data = self._read_resp(expected_cmd=CMD_TLSR_CPU_REGS)
        if not data or len(data) < 68:
            return None
        return dict(zip(REG_NAMES, struct.unpack("<17I", data[:68])))

    def read_mem(self, addr, length):
        payload = struct.pack("<IH", addr, length)
        for _ in range(2):
            self._send_cmd(CMD_TLSR_SWS_READ, payload)
            _, data = self._read_resp(expected_cmd=CMD_TLSR_SWS_READ, timeout=3.0)
            if data and len(data) >= 1 + length and data[0] == 1:
                return data[1 : 1 + length]
        return None

    def read_mem_reconfirm(self, addr, length, retries=3):
        r1 = None
        for _ in range(retries):
            r1 = self.read_mem(addr, length)
            if r1 is None:
                continue
            r2 = self.read_mem(addr, length)
            if r2 is not None and r1 == r2:
                return r1
        return r1

    def write_mem(self, addr, data_bytes):
        data_bytes = bytes(data_bytes)
        self._send_cmd(CMD_TLSR_SWS_WRITE, struct.pack("<I", addr) + data_bytes)
        _, data = self._read_resp(expected_cmd=CMD_TLSR_SWS_WRITE)
        if not (data and data[0] == 1):
            return False
        # Skip read-back verify for low hardware registers (< 0x0800)
        if addr < 0x0800:
            return True
        return self.read_mem(addr, len(data_bytes)) == data_bytes

    def wait_for_breakpoint(self, slot=None, timeout=5.0, poll_interval=0.02):
        t0 = time.time()
        while time.time() - t0 < timeout:
            st = self.get_status()
            if st:
                for bp in st["breakpoints"]:
                    if (slot is None or bp["slot"] == slot) and bp["hit"]:
                        return bp, self.read_regs()
            time.sleep(poll_interval)
        return None, None

    def run_until(self, addr, slot=0, timeout=5.0):
        _, halted = self.is_halted()
        if halted:
            self.resume()
        self.set_breakpoint(slot, addr)
        return self.wait_for_breakpoint(slot=slot, timeout=timeout)


def print_regs(regs):
    if not regs:
        print("Failed to read CPU registers.")
        return
    print("\n--- CPU Registers ---")
    for i in range(0, 13, 4):
        chunk = [f"R{j:02d}: 0x{regs[f'R{j}']:08x}" for j in range(i, min(i + 4, 13))]
        print("  " + "   ".join(chunk))
    print(f"  SP : 0x{regs['SP']:08x}   LR : 0x{regs['LR']:08x}   PC : 0x{regs['PC']:08x}   CPSR: 0x{regs['CPSR']:08x}")
    print("---------------------\n")


def print_status(st):
    if not st:
        print("Failed to read breakpoint status.")
        return
    print(f"\nMCU Status: {'HALTED' if st['halted'] else 'RUNNING'} (0x0602 = 0x{st['status_raw']:02x})")
    for bp in st["breakpoints"]:
        flags = (" [HIT]" if bp["hit"] else "") + (" [ENABLED]" if bp["enabled"] else " [DISABLED]")
        print(f"  BP{bp['slot']}: 0x{bp['addr']:06x} (ctrl=0x{bp['ctrl_raw']:02x}){flags}")
    print()


def hexdump(addr, data):
    for i in range(0, len(data), 16):
        chunk = data[i : i + 16]
        hex_str = " ".join(f"{b:02x}" for b in chunk)
        ascii_str = "".join(chr(b) if 32 <= b < 127 else "." for b in chunk)
        print(f"0x{addr + i:08x}:  {hex_str:<48}  |{ascii_str}|")


def repl(dbg):
    print("Telink SWS Debugger — type 'help' for commands, 'quit' to exit.\n")
    while True:
        try:
            line = input("tlsr-dbg> ").strip()
        except (EOFError, KeyboardInterrupt):
            print("\nExiting.")
            break
        if not line:
            continue
        parts = line.split()
        cmd = parts[0].lower()
        args = parts[1:]

        if cmd in ("q", "quit", "exit"):
            break
        elif cmd in ("h", "help"):
            print("""
Commands:
  init                     - Reset and catch CPU at reset vector
  halt                     - Halt CPU core
  resume / c / cont        - Resume CPU execution
  reset [ms]               - Hardware reset pulse
  regs                     - Dump CPU registers
  status                   - Read halt status and breakpoints
  bp <slot 0-3> <hex_addr> - Set hardware breakpoint
  clr <slot 0-3>           - Clear hardware breakpoint
  run_until <hex_addr> [s] - Run until breakpoint hits, then dump regs
  rd <hex_addr> [len]      - Read and hexdump memory (default 16)
  wr <hex_addr> <hexbytes> - Write hex bytes to memory
  quit                     - Exit
""")
        elif cmd == "init":
            ok, chip_id = dbg.init_debug()
            if ok:
                print(f"Connected. Chip ID: 0x{chip_id:04x}")
                print_regs(dbg.read_regs())
            else:
                print("Failed to initialize SWS debug connection.")
        elif cmd == "halt":
            if dbg.halt():
                print("CPU halted.")
                print_regs(dbg.read_regs())
            else:
                print("Failed to halt CPU.")
        elif cmd in ("resume", "c", "cont"):
            ok, was_reboot = dbg.resume()
            if ok and was_reboot:
                print("CPU rebooted.")
            elif ok:
                print("CPU resumed.")
            else:
                print("Failed to resume CPU.")
        elif cmd == "regs":
            print_regs(dbg.read_regs())
        elif cmd == "status":
            print_status(dbg.get_status())
        elif cmd == "reset":
            ms = int(args[0]) if args else 50
            dbg.hw_reset(ms)
            print(f"Reset pulsed ({ms} ms).")
        elif cmd == "bp":
            if len(args) < 2:
                print("Usage: bp <slot 0-3> <hex_addr>")
                continue
            slot, addr = int(args[0]), int(args[1], 16)
            print(f"Breakpoint {slot} set at 0x{addr:06x}." if dbg.set_breakpoint(slot, addr) else "Failed to set breakpoint.")
        elif cmd == "clr":
            if not args:
                print("Usage: clr <slot 0-3>")
                continue
            slot = int(args[0])
            print(f"Breakpoint {slot} cleared." if dbg.clear_breakpoint(slot) else "Failed to clear breakpoint.")
        elif cmd == "run_until":
            if not args:
                print("Usage: run_until <hex_addr> [timeout_sec]")
                continue
            addr = int(args[0], 16)
            tout = float(args[1]) if len(args) > 1 else 5.0
            bp, regs = dbg.run_until(addr, slot=0, timeout=tout)
            if bp and bp["hit"]:
                print(f"Breakpoint hit at 0x{bp['addr']:06x}.")
                print_regs(regs)
            elif regs:
                print("CPU halted, breakpoint hit flag not set.")
                print_regs(regs)
            else:
                print("Timed out waiting for breakpoint.")
        elif cmd == "rd":
            if not args:
                print("Usage: rd <hex_addr> [len]")
                continue
            addr = int(args[0], 16)
            length = int(args[1]) if len(args) > 1 else 16
            data = dbg.read_mem(addr, length)
            hexdump(addr, data) if data else print("Failed to read memory.")
        elif cmd == "wr":
            if len(args) < 2:
                print("Usage: wr <hex_addr> <hexbytes>")
                continue
            addr = int(args[0], 16)
            hex_data = bytes.fromhex(args[1])
            print(f"Wrote {len(hex_data)} bytes to 0x{addr:08x}." if dbg.write_mem(addr, hex_data) else "Failed to write memory.")
        else:
            print(f"Unknown command: '{cmd}'.")


def main():
    parser = argparse.ArgumentParser(description="Telink TLSR825x SWS Hardware Debugger")
    parser.add_argument("--port", default="/dev/ttyACM0", help="Programmer serial port (default: /dev/ttyACM0)")
    parser.add_argument("--baud", type=int, default=230400, help="Serial baud rate (default: 230400)")
    subparsers = parser.add_subparsers(dest="command")

    subparsers.add_parser("init", help="Reset and catch CPU at reset vector")
    subparsers.add_parser("attach", help="Attach passively without resetting or halting")
    subparsers.add_parser("halt", help="Halt CPU core")
    subparsers.add_parser("resume", help="Resume CPU execution")
    subparsers.add_parser("is_halted", help="Check whether CPU is halted")
    subparsers.add_parser("regs", help="Dump CPU registers")
    subparsers.add_parser("status", help="Read breakpoint and halt status")
    subparsers.add_parser("repl", help="Start interactive REPL")

    bp_parser = subparsers.add_parser("bp", help="Set hardware breakpoint")
    bp_parser.add_argument("slot", type=int, choices=[0, 1, 2, 3])
    bp_parser.add_argument("addr", type=lambda x: int(x, 0))

    clr_parser = subparsers.add_parser("clr", help="Clear hardware breakpoint")
    clr_parser.add_argument("slot", type=int, choices=[0, 1, 2, 3])

    run_parser = subparsers.add_parser("run_until", help="Set breakpoint and wait for hit")
    run_parser.add_argument("addr", type=lambda x: int(x, 0))
    run_parser.add_argument("--timeout", type=float, default=5.0)

    rd_parser = subparsers.add_parser("rd", help="Read memory")
    rd_parser.add_argument("addr", type=lambda x: int(x, 0))
    rd_parser.add_argument("length", type=int, default=16, nargs="?")
    rd_parser.add_argument("--reconfirm", action="store_true", help="Read twice and require match")

    wr_parser = subparsers.add_parser("wr", help="Write memory")
    wr_parser.add_argument("addr", type=lambda x: int(x, 0))
    wr_parser.add_argument("hex_data", type=str)

    args = parser.parse_args()
    dbg = TelinkSWSDebugger(port=args.port, baud=args.baud)

    try:
        if args.command == "init":
            ok, chip_id = dbg.init_debug()
            if ok:
                print(f"Connected. Chip ID: 0x{chip_id:04x}")
                print_regs(dbg.read_regs())
            else:
                print("Failed to initialize SWS debug connection.")
                sys.exit(1)
        elif args.command == "attach":
            ok, chip_id = dbg.attach_passive()
            if ok:
                print(f"Passively attached. Chip ID: 0x{chip_id:04x}")
                _, halted = dbg.is_halted()
                print(f"Target CPU state: {'HALTED' if halted else 'RUNNING'}")
            else:
                print("Failed to passively attach.")
                sys.exit(1)
        elif args.command == "is_halted":
            ok, halted = dbg.is_halted()
            if ok:
                print(f"Target CPU state: {'HALTED' if halted else 'RUNNING'}")
            else:
                print("Failed to query target state.")
                sys.exit(1)
        elif args.command == "halt":
            if dbg.halt():
                print("CPU halted.")
                print_regs(dbg.read_regs())
            else:
                print("Failed to halt CPU.")
                sys.exit(1)
        elif args.command == "resume":
            ok, was_reboot = dbg.resume()
            if ok and was_reboot:
                print("CPU rebooted.")
            elif ok:
                print("CPU resumed.")
            else:
                print("Failed to resume CPU.")
                sys.exit(1)
        elif args.command == "regs":
            print_regs(dbg.read_regs())
        elif args.command == "status":
            print_status(dbg.get_status())
        elif args.command == "bp":
            if dbg.set_breakpoint(args.slot, args.addr):
                print(f"Breakpoint {args.slot} set at 0x{args.addr:06x}.")
            else:
                print("Failed to set breakpoint.")
                sys.exit(1)
        elif args.command == "clr":
            if dbg.clear_breakpoint(args.slot):
                print(f"Breakpoint {args.slot} cleared.")
            else:
                print("Failed to clear breakpoint.")
                sys.exit(1)
        elif args.command == "run_until":
            bp, regs = dbg.run_until(args.addr, timeout=args.timeout)
            if bp and bp["hit"]:
                print(f"Breakpoint hit at 0x{bp['addr']:06x}.")
                print_regs(regs)
            elif regs:
                print("CPU halted, breakpoint hit flag not set.")
                print_regs(regs)
            else:
                print("Timed out waiting for breakpoint.")
                sys.exit(1)
        elif args.command == "rd":
            data = dbg.read_mem_reconfirm(args.addr, args.length) if args.reconfirm else dbg.read_mem(args.addr, args.length)
            if data:
                hexdump(args.addr, data)
            else:
                print("Failed to read memory.")
                sys.exit(1)
        elif args.command == "wr":
            data = bytes.fromhex(args.hex_data)
            if dbg.write_mem(args.addr, data):
                print(f"Wrote {len(data)} bytes to 0x{args.addr:08x}.")
            else:
                print("Failed to write memory.")
                sys.exit(1)
        elif args.command == "repl" or args.command is None:
            repl(dbg)
    finally:
        dbg.close()


if __name__ == "__main__":
    main()
