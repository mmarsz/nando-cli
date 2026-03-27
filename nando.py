#!/usr/bin/env python3
"""
NANDO CLI - NAND Programmer Tool for TH58NVG4S0HTA20
Communicates with NANDO open-source NAND programmer firmware.
"""
import serial
import struct
import argparse
import sys
import time
import math
import os

# --- Protocol constants (from firmware cmd.h) ---
CMD_NAND_READ_ID  = 0x00
CMD_NAND_ERASE    = 0x01
CMD_NAND_READ     = 0x02
CMD_NAND_WRITE_S  = 0x03
CMD_NAND_WRITE_D  = 0x04
CMD_NAND_WRITE_E  = 0x05
CMD_NAND_CONF     = 0x06
CMD_NAND_READ_BB  = 0x07
CMD_VERSION_GET   = 0x08

RESP_DATA   = 0x00
RESP_STATUS = 0x01

STATUS_OK        = 0x00
STATUS_ERROR     = 0x01
STATUS_BB        = 0x02
STATUS_WRITE_ACK = 0x03
STATUS_BB_SKIP   = 0x04
STATUS_PROGRESS  = 0x05

CHIP_HAL_PARALLEL = 0

# Firmware error code names
ERR_NAMES = {
    1: "INTERNAL", 100: "ADDR_EXCEEDED", 101: "ADDR_INVALID",
    102: "ADDR_NOT_ALIGN", 103: "NAND_WR", 104: "NAND_RD",
    105: "NAND_ERASE", 106: "CHIP_NOT_CONF", 107: "CMD_DATA_SIZE",
    108: "CMD_INVALID", 109: "BUF_OVERFLOW", 110: "LEN_NOT_ALIGN",
    111: "LEN_EXCEEDED", 112: "LEN_INVALID", 113: "BBT_OVERFLOW",
}

# --- TH58NVG4S0HTA20 chip parameters ---
# Geometry
PAGE_SIZE   = 4096
SPARE_SIZE  = 256
PAGES_PER_BLOCK = 64
BLOCK_SIZE  = PAGE_SIZE * PAGES_PER_BLOCK  # 256KB
TOTAL_SIZE  = 2 * 1024 * 1024 * 1024       # 2GB total (2 CEs, 1GB each)
BB_MARK_OFF = 0

# Address cycles (from datasheet Table 1: 2 col + 3 row = 5 cycles)
ROW_CYCLES = 3
COL_CYCLES = 2

# Timing from datasheet page 6 (AC characteristics, min values in ns)
TIMINGS = {
    'tCS': 20, 'tCLS': 12, 'tALS': 12, 'tCLR': 10, 'tAR': 10,
    'tWP': 12, 'tRP': 12, 'tDS': 12, 'tCH': 5, 'tCLH': 5,
    'tALH': 5, 'tWC': 25, 'tRC': 25, 'tREA': 20,
}

# NAND commands (from datasheet Table 3)
NAND_CMD_READ1       = 0x00
NAND_CMD_READ2       = 0x30
NAND_CMD_READ_SPARE  = 0x00
NAND_CMD_READ_ID     = 0x90
NAND_CMD_RESET       = 0xFF
NAND_CMD_WRITE1      = 0x80
NAND_CMD_WRITE2      = 0x10
NAND_CMD_ERASE1      = 0x60
NAND_CMD_ERASE2      = 0xD0
NAND_CMD_STATUS      = 0x70
NAND_CMD_SET_FEATURES = 0xEF


def calculate_fsmc_params(t):
    """Calculate STM32 FSMC timing registers from NAND timing parameters."""
    tHCLK = 13.88  # ns (1/72 MHz)
    tsuD_NOE = 25  # ns

    # Setup time
    max_set = max(t['tCS'], t['tCLS'], t['tALS'], t['tCLR'], t['tAR'])
    setup = (max_set - t['tWP']) / tHCLK - 1
    setup = max(math.ceil(setup), 1) if setup > 0 else 1

    # Wait time
    wait = max(
        (max(t['tWP'], t['tRP']) / tHCLK) - 1,
        ((t['tREA'] + tsuD_NOE) / tHCLK) - 1,
    )
    wait = math.ceil(wait) if wait > 0 else 0

    # HiZ time
    hiz_val = max(t['tCH'], t['tALS'], t['tCLS']) + (t['tWP'] - t['tDS'])
    hiz = math.ceil(hiz_val / tHCLK - 1) if hiz_val / tHCLK - 1 > 0 else 0

    # Hold time
    hold_val = max(t['tCH'], t['tCLH'], t['tALH'])
    hold = math.ceil(hold_val / tHCLK - 1) if hold_val / tHCLK - 1 > 0 else 0
    hold = max(hold, 2)

    # Verify cycle time constraint
    while ((setup + 1) + (wait + 1) + (hold + 1)) * tHCLK < max(t['tWC'], t['tRC']):
        setup += 1

    # AR and CLR
    ar = math.ceil(t['tAR'] / tHCLK - 4 - setup)
    ar = ar if ar > 0 else 0
    clr = math.ceil(t['tCLR'] / tHCLK - 4 - setup)
    clr = clr if clr > 0 else 0

    return setup, wait, hold, hiz, clr, ar


def build_conf_packet():
    """Build the CMD_NAND_CONF + ParallelChipConf packet."""
    setup, wait, hold, hiz, clr, ar = calculate_fsmc_params(TIMINGS)

    # ConfCmd: code(1) + hal(1) + pageSize(4) + blockSize(4) + totalSize(8) + spareSize(4) + bbMarkOff(1) = 23 bytes
    conf = struct.pack('<BBIIQIB',
        CMD_NAND_CONF, CHIP_HAL_PARALLEL,
        PAGE_SIZE, BLOCK_SIZE, TOTAL_SIZE, SPARE_SIZE, BB_MARK_OFF,
    )

    # ParallelChipConf: 22 bytes
    hal = struct.pack('<22B',
        setup, wait, hold, hiz, clr, ar,
        ROW_CYCLES, COL_CYCLES,
        NAND_CMD_READ1, NAND_CMD_READ2, NAND_CMD_READ_SPARE,
        NAND_CMD_READ_ID, NAND_CMD_RESET,
        NAND_CMD_WRITE1, NAND_CMD_WRITE2,
        NAND_CMD_ERASE1, NAND_CMD_ERASE2,
        NAND_CMD_STATUS, NAND_CMD_SET_FEATURES,
        0, 0, 0,  # ECC: addr, enable val, disable val
    )

    return conf + hal


def fmt_size(n):
    """Format byte count as human-readable string."""
    for unit in ('B', 'KB', 'MB', 'GB'):
        if n < 1024:
            return f"{n:.1f} {unit}" if unit != 'B' else f"{n} {unit}"
        n /= 1024
    return f"{n:.1f} TB"


def err_name(code):
    return ERR_NAMES.get(code, f"UNKNOWN({code})")


class NandoProgrammer:
    def __init__(self, port, timeout=5):
        # Handle ttyacm/ttyACM case sensitivity
        if port.lower().startswith('/dev/ttyacm') and not os.path.exists(port):
            for alt in [port.replace('ttyacm', 'ttyACM'), port.replace('ttyACM', 'ttyacm')]:
                if os.path.exists(alt):
                    print(f"Note: Using '{alt}' instead of '{port}'")
                    port = alt
                    break

        try:
            self.ser = serial.Serial(port, 115200, timeout=timeout)
        except serial.SerialException as e:
            if "Permission denied" in str(e):
                print(f"Error: Permission denied for {port}.")
                print("  sudo usermod -aG dialout $USER  (then re-login)")
                sys.exit(1)
            elif "No such file" in str(e):
                print(f"Error: {port} not found.")
                sys.exit(1)
            raise

        # Drain any leftover data from previous sessions
        time.sleep(0.5)
        self.ser.reset_input_buffer()
        self.ser.reset_output_buffer()
        while self.ser.in_waiting:
            self.ser.read(self.ser.in_waiting)
            time.sleep(0.1)

    def close(self):
        if hasattr(self, 'ser') and self.ser.is_open:
            self.ser.close()

    def _read(self, n):
        """Read exactly n bytes or raise."""
        data = self.ser.read(n)
        if len(data) != n:
            raise TimeoutError(f"Timeout: got {len(data)}/{n} bytes")
        return data

    def _read_header(self):
        """Read a 2-byte response header, return (code, info)."""
        h = self._read(2)
        return h[0], h[1]

    def _expect_status_ok(self, context="Command"):
        """Read a response header and expect RESP_STATUS + STATUS_OK."""
        code, info = self._read_header()
        if code == RESP_STATUS:
            if info == STATUS_OK:
                return
            elif info == STATUS_ERROR:
                err = self._read(1)[0]
                raise RuntimeError(f"{context} error: {err_name(err)}")
            else:
                raise RuntimeError(f"{context}: unexpected status {info:#x}")
        raise RuntimeError(f"{context}: unexpected response {code:#x}")

    # --- Commands ---

    def get_version(self):
        self.ser.write(struct.pack('<B', CMD_VERSION_GET))
        code, info = self._read_header()
        if code == RESP_STATUS and info == STATUS_ERROR:
            err = self._read(1)[0]
            raise RuntimeError(f"Version error: {err_name(err)}")
        if code != RESP_DATA or info != 4:
            raise RuntimeError(f"Bad version response: {code:#x}/{info:#x}")
        major, minor, build = struct.unpack('<BBH', self._read(4))
        return f"{major}.{minor}.{build}"

    def configure(self):
        self.ser.write(build_conf_packet())
        self._expect_status_ok("Configure")

    def read_id(self):
        self.ser.write(struct.pack('<B', CMD_NAND_READ_ID))
        code, info = self._read_header()
        if code == RESP_STATUS and info == STATUS_ERROR:
            err = self._read(1)[0]
            raise RuntimeError(f"Read ID error: {err_name(err)}")
        if code != RESP_DATA or info != 6:
            raise RuntimeError(f"Bad read ID response: {code:#x}/{info:#x}")
        return list(self._read(6))

    def read_data(self, addr, length, skip_bb=False, inc_spare=False, callback=None):
        """
        Read data from NAND. Returns bytearray.
        callback(bytes_so_far, total) is called periodically for progress.
        """
        flags = 0
        if skip_bb:  flags |= 1
        if inc_spare: flags |= 2

        self.ser.write(struct.pack('<BQQB', CMD_NAND_READ, addr, length, flags))

        data = bytearray()
        while len(data) < length:
            code, info = self._read_header()

            if code == RESP_DATA:
                if info == 0:
                    raise RuntimeError("Zero-length data packet")
                data.extend(self._read(info))
                if callback:
                    callback(len(data), length)

            elif code == RESP_STATUS:
                if info == STATUS_OK:
                    break
                elif info == STATUS_ERROR:
                    err = self._read(1)[0]
                    raise RuntimeError(f"Read error: {err_name(err)}")
                elif info == STATUS_BB:
                    bb = struct.unpack('<QI', self._read(12))
                    sys.stderr.write(f"\n  [!] Bad block at {bb[0]:#x} (size {bb[1]:#x})\n")
                elif info == STATUS_BB_SKIP:
                    bb = struct.unpack('<QI', self._read(12))
                    sys.stderr.write(f"\n  [i] Skipped bad block at {bb[0]:#x}\n")
                elif info == STATUS_PROGRESS:
                    self._read(8)  # consume progress value
                else:
                    raise RuntimeError(f"Unexpected status: {info:#x}")
            else:
                raise RuntimeError(f"Unexpected response: {code:#x}")

        return data

    def read_spare_to_file(self, filepath):
        """Read full chip with spare, write only spare bytes (OOB) to file."""
        pages_total = TOTAL_SIZE // PAGE_SIZE
        read_length = pages_total * (PAGE_SIZE + SPARE_SIZE)
        block_size = PAGE_SIZE + SPARE_SIZE

        self.ser.write(struct.pack('<BQQB', CMD_NAND_READ, 0, read_length, 2))  # flags=2 inc_spare

        start = time.time()
        last_print = 0
        stream_pos = 0      # absolute bytes received from firmware
        spare_written = 0   # spare bytes written to file
        spare_total = pages_total * SPARE_SIZE

        with open(filepath, 'wb') as f:
            while stream_pos < read_length:
                hdr = self.ser.read(2)
                if len(hdr) < 2:
                    continue
                code, info = hdr[0], hdr[1]

                if code == RESP_DATA:
                    chunk = self._read(info)
                    chunk_len = len(chunk)

                    # Extract only spare bytes from this chunk
                    i = 0
                    while i < chunk_len:
                        abs_pos = stream_pos + i
                        offset = abs_pos % block_size
                        if offset < PAGE_SIZE:
                            # main data: skip to spare start or end of chunk
                            skip = min(PAGE_SIZE - offset, chunk_len - i)
                            i += skip
                        else:
                            # spare area: take bytes until block end or chunk end
                            take = min(block_size - offset, chunk_len - i)
                            f.write(chunk[i:i + take])
                            spare_written += take
                            i += take

                    stream_pos += chunk_len

                    now = time.time()
                    if now - last_print >= 0.3 or stream_pos >= read_length:
                        elapsed = now - start
                        speed_kbs = (stream_pos / 1024) / elapsed if elapsed > 0 else 0
                        pct = stream_pos / read_length * 100
                        eta = (read_length - stream_pos) / (speed_kbs * 1024) if speed_kbs > 0 else 0
                        filled = int(30 * pct / 100)
                        bar = '#' * filled + '-' * (30 - filled)
                        sys.stdout.write(
                            f"\r  [{bar}] {pct:5.1f}% | "
                            f"spare {fmt_size(spare_written)}/{fmt_size(spare_total)} | "
                            f"{speed_kbs:.0f} KB/s | ETA {eta:.0f}s  "
                        )
                        sys.stdout.flush()
                        last_print = now

                elif code == RESP_STATUS:
                    if info == STATUS_OK:
                        break
                    elif info == STATUS_ERROR:
                        err = self._read(1)[0]
                        print(f"\n  Error: {err_name(err)}")
                        return False
                    elif info == STATUS_BB:
                        bb = struct.unpack('<QI', self._read(12))
                        sys.stdout.write(f"\n  [!] Bad block at {bb[0]:#x} (size {bb[1]:#x})\n")
                    elif info == STATUS_BB_SKIP:
                        bb = struct.unpack('<QI', self._read(12))
                        sys.stdout.write(f"\n  [i] Skipped bad block at {bb[0]:#x}\n")
                    elif info == STATUS_PROGRESS:
                        self._read(8)
                    else:
                        print(f"\n  Unexpected status: {info:#x}")
                        return False

        elapsed = time.time() - start
        speed = (stream_pos / 1024) / elapsed if elapsed > 0 else 0
        print(f"\n  Done. {fmt_size(spare_written)} spare in {elapsed:.1f}s ({speed:.0f} KB/s raw)")
        return True

    def read_to_file(self, addr, length, filepath, skip_bb=False, inc_spare=False):
        """Stream read directly to file with progress bar."""
        flags = 0
        if skip_bb:  flags |= 1
        if inc_spare: flags |= 2

        self.ser.write(struct.pack('<BQQB', CMD_NAND_READ, addr, length, flags))

        start = time.time()
        last_print = 0
        total_read = 0

        with open(filepath, 'wb') as f:
            while total_read < length:
                hdr = self.ser.read(2)
                if len(hdr) < 2:
                    continue
                code, info = hdr[0], hdr[1]

                if code == RESP_DATA:
                    chunk = self._read(info)
                    f.write(chunk)
                    total_read += info

                    now = time.time()
                    if now - last_print >= 0.3 or total_read >= length:
                        elapsed = now - start
                        speed_kbs = (total_read / 1024) / elapsed if elapsed > 0 else 0
                        pct = total_read / length * 100
                        eta = (length - total_read) / (speed_kbs * 1024) if speed_kbs > 0 else 0

                        filled = int(30 * pct / 100)
                        bar = '#' * filled + '-' * (30 - filled)
                        sys.stdout.write(
                            f"\r  [{bar}] {pct:5.1f}% | "
                            f"{fmt_size(total_read)}/{fmt_size(length)} | "
                            f"{speed_kbs:.0f} KB/s | ETA {eta:.0f}s  "
                        )
                        sys.stdout.flush()
                        last_print = now

                elif code == RESP_STATUS:
                    if info == STATUS_OK:
                        break
                    elif info == STATUS_ERROR:
                        err = self._read(1)[0]
                        print(f"\n  Error: {err_name(err)}")
                        return False
                    elif info == STATUS_BB:
                        bb = struct.unpack('<QI', self._read(12))
                        sys.stdout.write(f"\n  [!] Bad block at {bb[0]:#x} (size {bb[1]:#x})\n")
                    elif info == STATUS_BB_SKIP:
                        bb = struct.unpack('<QI', self._read(12))
                        sys.stdout.write(f"\n  [i] Skipped bad block at {bb[0]:#x}\n")
                    elif info == STATUS_PROGRESS:
                        self._read(8)
                    else:
                        print(f"\n  Unexpected status: {info:#x}")
                        return False

        elapsed = time.time() - start
        speed = (total_read / 1024) / elapsed if elapsed > 0 else 0
        print(f"\n  Done. {fmt_size(total_read)} in {elapsed:.1f}s ({speed:.0f} KB/s)")
        return True


# --- CLI ---

def cmd_info(args):
    prog = NandoProgrammer(args.port)
    try:
        ver = prog.get_version()
        print(f"Firmware : {ver}")
        prog.configure()
        chip_id = prog.read_id()
        id_str = ' '.join(f'{b:02X}' for b in chip_id)
        print(f"Chip ID  : {id_str}")
        maker = {0x98: "Kioxia/Toshiba", 0xAD: "Hynix", 0x2C: "Micron", 0x01: "Spansion", 0xC2: "Macronix"}
        print(f"Maker    : {maker.get(chip_id[0], 'Unknown')}")
    finally:
        prog.close()


def cmd_read(args):
    length = args.length
    if length == 0:
        length = TOTAL_SIZE
        if args.inc_spare:
            pages = TOTAL_SIZE // PAGE_SIZE
            length = pages * (PAGE_SIZE + SPARE_SIZE)

    prog = NandoProgrammer(args.port)
    try:
        ver = prog.get_version()
        print(f"Firmware : {ver}")
        prog.configure()

        chip_id = prog.read_id()
        print(f"Chip ID  : {' '.join(f'{b:02X}' for b in chip_id)}")
        print(f"Reading  : {fmt_size(length)} from {args.addr:#x} -> {args.file}")
        if args.skip_bb:
            print(f"  Bad block skip: ON")
        print()

        ok = prog.read_to_file(args.addr, length, args.file,
                               skip_bb=args.skip_bb, inc_spare=args.inc_spare)
        if not ok:
            sys.exit(1)
    finally:
        prog.close()


def cmd_spare(args):
    pages_total = TOTAL_SIZE // PAGE_SIZE
    spare_total = pages_total * SPARE_SIZE
    print(f"Reading spare/OOB only: {fmt_size(spare_total)} -> {args.file}")
    print(f"  ({pages_total} pages x {SPARE_SIZE} bytes spare each)")
    print()

    prog = NandoProgrammer(args.port)
    try:
        ver = prog.get_version()
        print(f"Firmware : {ver}")
        prog.configure()
        chip_id = prog.read_id()
        print(f"Chip ID  : {' '.join(f'{b:02X}' for b in chip_id)}")
        print()
        ok = prog.read_spare_to_file(args.file)
        if not ok:
            sys.exit(1)
    finally:
        prog.close()


def cmd_dump_page(args):
    prog = NandoProgrammer(args.port)
    try:
        prog.get_version()
        prog.configure()

        page_len = PAGE_SIZE + SPARE_SIZE if args.inc_spare else PAGE_SIZE
        data = prog.read_data(args.addr, page_len, skip_bb=False, inc_spare=args.inc_spare)
        print(f"Page at {args.addr:#x} ({len(data)} bytes):\n")

        for off in range(0, len(data), 16):
            row = data[off:off+16]
            hexpart = ' '.join(f'{b:02X}' for b in row)
            ascpart = ''.join(chr(b) if 32 <= b < 127 else '.' for b in row)
            print(f"  {off:04X}: {hexpart:<48s}  {ascpart}")
    finally:
        prog.close()


def main():
    parser = argparse.ArgumentParser(
        description="NANDO CLI - TH58NVG4S0HTA20 NAND Programmer",
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument("-p", "--port", default="/dev/ttyACM0", help="Serial port (default: /dev/ttyACM0)")
    sub = parser.add_subparsers(dest="command", required=True)

    # info
    sub.add_parser("info", help="Show firmware version and chip ID")

    # read (full dump to file)
    p_read = sub.add_parser("read", help="Read NAND to file")
    p_read.add_argument("file", help="Output filename")
    p_read.add_argument("--addr", type=lambda x: int(x, 0), default=0, help="Start address (default: 0)")
    p_read.add_argument("--length", type=lambda x: int(x, 0), default=0, help="Bytes to read (default: full chip)")
    p_read.add_argument("--skip-bb", action="store_true", help="Skip bad blocks (firmware BBT limited to 20)")
    p_read.add_argument("--inc-spare", action="store_true", help="Include 256-byte spare area per page")

    # spare (spare/OOB-only dump)
    p_spare = sub.add_parser("spare", help="Dump only spare/OOB area (256 bytes per page)")
    p_spare.add_argument("file", help="Output filename")

    # page (hex dump a single page)
    p_page = sub.add_parser("page", help="Hex dump a single page")
    p_page.add_argument("--addr", type=lambda x: int(x, 0), default=0, help="Page-aligned address")
    p_page.add_argument("--inc-spare", action="store_true", help="Include spare area")

    args = parser.parse_args()

    if args.command == "info":
        cmd_info(args)
    elif args.command == "read":
        cmd_read(args)
    elif args.command == "spare":
        cmd_spare(args)
    elif args.command == "page":
        cmd_dump_page(args)


if __name__ == "__main__":
    main()
