#!/usr/bin/env python3
import serial
import struct
import time
import math
import argparse
import sys
import os

# --- Constants from cmd.h ---
CMD_NAND_READ_ID     = 0x00
CMD_NAND_ERASE       = 0x01
CMD_NAND_READ        = 0x02
CMD_NAND_WRITE_S     = 0x03
CMD_NAND_WRITE_D     = 0x04
CMD_NAND_WRITE_E     = 0x05
CMD_NAND_CONF        = 0x06
CMD_NAND_READ_BB     = 0x07
CMD_VERSION_GET      = 0x08

CHIP_HAL_PARALLEL = 0

# Response Headers
RESP_HEADER_SIZE = 2 # code + info

# --- Chip Parameters (TH58NVG4S0HTA20) ---
# Specification:
# Page Size: 4096 + 256 bytes = 4352 bytes
# Block Size: 64 pages
# Total Size: 2 CEs x 8 Gbit = 2048 MB = 2 * 1024 * 1024 * 1024 bytes
# Spare Size: 256 bytes

# Timing from TH58NVG4S0HTA20 datasheet (page 6, AC characteristics)
# Units: ns (minimum values)
T_CS  = 20
T_CLS = 12
T_ALS = 12
T_CLR = 10
T_AR  = 10
T_WP  = 12
T_RP  = 12
T_DS  = 12
T_CH  = 5
T_CLH = 5
T_ALH = 5
T_WC  = 25
T_RC  = 25
T_REA = 20

# Commands
CMD_READ1 = 0x00
CMD_READ2 = 0x30
CMD_READ_SPARE = 0x00 
CMD_READ_ID = 0x90
CMD_RESET = 0xFF
CMD_WRITE1 = 0x80
CMD_WRITE2 = 0x10
CMD_ERASE1 = 0x60
CMD_ERASE2 = 0xD0
CMD_STATUS = 0x70
CMD_SET_FEATURES = 0xEF

# Response codes
RESP_DATA   = 0x00
RESP_STATUS = 0x01

# Status codes
STATUS_OK        = 0x00
STATUS_ERROR     = 0x01
STATUS_BB        = 0x02
STATUS_WRITE_ACK = 0x03
STATUS_BB_SKIP   = 0x04
STATUS_PROGRESS  = 0x05

class NandoProgrammer:
    def __init__(self, port, timeout=1):
        # Handle common Linux case sensitivity issue
        if port.lower().startswith('/dev/ttyacm') and not os.path.exists(port):
            alternative = port.replace('ttyacm', 'ttyACM') # Check ttyacm -> ttyACM
            if not os.path.exists(alternative):
                 alternative = port.replace('ttyACM', 'ttyacm') # Check ttyACM -> ttyacm just in case
            
            if os.path.exists(alternative):
                print(f"Note: '{port}' not found, using '{alternative}' instead.")
                port = alternative
        
        try:
            self.ser = serial.Serial(port, 115200, timeout=timeout) # Baudrate doesn't matter for USB CDC
        except serial.SerialException as e:
            if "Permission denied" in str(e):
                print(f"Error: Permission denied for {port}.")
                print("Try running with 'sudo' or add your user to the dialout group:")
                print(f"  sudo usermod -aG dialout $USER")
                print("  (Log out and back in for group changes to take effect)")
                sys.exit(1)
            elif "No such file" in str(e):
                print(f"Error: Port {port} not found.")
                print("Check connections and verify the device name (e.g., /dev/ttyACM0).")
                sys.exit(1)
            raise e

        # Clear buffer
        self.ser.reset_input_buffer()
        self.ser.reset_output_buffer()

    def close(self):
        if hasattr(self, 'ser') and self.ser.is_open:
            self.ser.close()

    def _read_response(self, expected_size):
        data = self.ser.read(expected_size)
        if len(data) != expected_size:
            raise TimeoutError(f"Timeout reading response. Got {len(data)} bytes, expected {expected_size}.")
        return data

    def get_version(self):
        cmd = struct.pack('<B', CMD_VERSION_GET)
        self.ser.write(cmd)

        # Response: Header(2) + Version(4)
        resp = self._read_response(2)
        code, info = resp[0], resp[1]
        if code == RESP_STATUS and info == STATUS_ERROR:
            err = self._read_response(1)
            raise RuntimeError(f"Get version failed with error code: {err[0]}")
        if code != RESP_DATA or info != 4:
            raise RuntimeError(f"Unexpected version response: code={code:#x} info={info:#x}")
        ver_data = self._read_response(4)
        major, minor, build = struct.unpack('<BBH', ver_data)
        return f"{major}.{minor}.{build}"

    def configure_chip(self, config_bytes):
        self.ser.write(config_bytes)
        resp = self._read_response(2)
        code, info = resp[0], resp[1]
        if code == RESP_STATUS:
            if info == STATUS_OK:
                return 0
            elif info == STATUS_ERROR:
                err = self._read_response(1)
                raise RuntimeError(f"Configure failed with error code: {err[0]}")
            else:
                raise RuntimeError(f"Unexpected status info: {info:#x}")
        else:
            raise RuntimeError(f"Unexpected response code: {code:#x}")

    def read_id(self):
        cmd = struct.pack('<B', CMD_NAND_READ_ID)
        self.ser.write(cmd)

        # Response: Header(2) + ChipId(6)
        resp = self._read_response(2)
        code, info = resp[0], resp[1]
        if code == RESP_STATUS and info == STATUS_ERROR:
            err = self._read_response(1)
            raise RuntimeError(f"Read ID failed with error code: {err[0]}")
        if code != RESP_DATA or info != 6:
            raise RuntimeError(f"Unexpected read ID response: code={code:#x} info={info:#x}")
        chip_id = self._read_response(6)
        return list(chip_id)

    def read_page(self, addr, length, skip_bb=True, inc_spare=False):
        flags = 0
        if skip_bb: flags |= 1
        if inc_spare: flags |= 2

        cmd = struct.pack('<BQQB', CMD_NAND_READ, addr, length, flags)
        self.ser.write(cmd)

        # Firmware sends data in chunked packets:
        #   [RESP_DATA(0x00), chunk_len, <chunk_data>] - max 62 bytes data per packet
        # Interleaved with possible status packets for bad blocks.
        # Read terminates when we've received 'length' bytes of data.
        data = bytearray()
        while len(data) < length:
            header = self._read_response(2)
            code, info = header[0], header[1]

            if code == RESP_DATA:
                chunk_len = info
                if chunk_len == 0:
                    raise RuntimeError("Received zero-length data packet")
                chunk = self._read_response(chunk_len)
                data.extend(chunk)

            elif code == RESP_STATUS:
                if info == STATUS_ERROR:
                    err = self._read_response(1)
                    raise RuntimeError(f"Read failed with error code: {err[0]}")
                elif info == STATUS_BB:
                    # Bad block: addr(8) + size(4)
                    bb_data = self._read_response(12)
                    bb_addr, bb_size = struct.unpack('<QI', bb_data)
                    print(f"Warning: Bad block at {bb_addr:#x} size {bb_size:#x}")
                elif info == STATUS_BB_SKIP:
                    bb_data = self._read_response(12)
                    bb_addr, bb_size = struct.unpack('<QI', bb_data)
                    print(f"Skipped bad block at {bb_addr:#x} size {bb_size:#x}")
                elif info == STATUS_OK:
                    break
                else:
                    raise RuntimeError(f"Unexpected status: {info:#x}")
            else:
                raise RuntimeError(f"Unexpected response code: {code:#x}")

        return bytes(data)

def calculate_stm_conf(chip_params):
    # Re-implementation of ParallelChipInfo::chipInfoToStmParams
    # chip_params is a dict of timings in ns
    
    tHCLK = 13.88 # ns (1/72 MHz)
    tsuD_NOE = 25 # ns
    
    T_CS  = chip_params['tCS']
    T_CLS = chip_params['tCLS']
    T_ALS = chip_params['tALS']
    T_CLR = chip_params['tCLR']
    T_AR  = chip_params['tAR']
    T_WP  = chip_params['tWP']
    T_RP  = chip_params['tRP']
    T_DS  = chip_params['tDS']
    T_CH  = chip_params['tCH']
    T_CLH = chip_params['tCLH']
    T_ALH = chip_params['tALH']
    T_WC  = chip_params['tWC']
    T_RC  = chip_params['tRC']
    T_REA = chip_params['tREA']

    # Set time
    max_set = max(T_CS, T_CLS, T_ALS, T_CLR, T_AR)
    setup_time_cycles = (max_set - T_WP) / tHCLK - 1
    setup_time_cycles = math.ceil(setup_time_cycles) if setup_time_cycles > 0 else 0
    if setup_time_cycles < 1: setup_time_cycles = 1 # Minimum 1
    
    # Wait time
    wait_time_cycles_1 = (max(T_WP, T_RP) / tHCLK) - 1
    wait_time_cycles_2 = ((T_REA + tsuD_NOE) / tHCLK) - 1
    
    wait_time_cycles = max(wait_time_cycles_1, wait_time_cycles_2)
    wait_time_cycles = math.ceil(wait_time_cycles) if wait_time_cycles > 0 else 0
    
    # Hold time
    hiZ_val = max(T_CH, T_ALS, T_CLS) + (T_WP - T_DS)
    hiz_cycles = (hiZ_val / tHCLK) - 1
    hiz_cycles = math.ceil(hiz_cycles) if hiz_cycles > 0 else 0
    
    hold_val = max(T_CH, T_CLH, T_ALH)
    hold_cycles = (hold_val / tHCLK) - 1
    hold_cycles = math.ceil(hold_cycles) if hold_cycles > 0 else 0
    if hold_cycles < 2: hold_cycles = 2 # Minimum 2
    
    # Verify Cycle time constraints
    while True:
        total_cycle_ns = ((setup_time_cycles + 1) + (wait_time_cycles + 1) + (hold_cycles + 1)) * tHCLK
        if total_cycle_ns >= max(T_WC, T_RC):
            break
        setup_time_cycles += 1
        
    ar_cycles = (T_AR / tHCLK) - 4 - setup_time_cycles
    ar_cycles = math.ceil(ar_cycles) if ar_cycles > 0 else 0
    
    clr_cycles = (T_CLR / tHCLK) - 4 - setup_time_cycles
    clr_cycles = math.ceil(clr_cycles) if clr_cycles > 0 else 0
    
    return {
        'setupTime': int(setup_time_cycles),
        'waitSetupTime': int(wait_time_cycles),
        'holdSetupTime': int(hold_cycles),
        'hiZSetupTime': int(hiz_cycles),
        'clrSetupTime': int(clr_cycles),
        'arSetupTime': int(ar_cycles),
    }

def main():
    parser = argparse.ArgumentParser(description="TH58NVG4S0HTA20 NAND Driver")
    parser.add_argument("-p", "--port", default="/dev/ttyACM0", help="Serial port")
    parser.add_argument("--action", choices=["id", "read", "erase"], default="id")
    parser.add_argument("--addr", type=lambda x: int(x, 0), default=0, help="Address (hex/dec)")
    parser.add_argument("--len", type=int, default=4352, help="Length to read")
    parser.add_argument("--inc-spare", action="store_true", help="Include spare area in read")
    parser.add_argument("--skip-bb", action="store_true", default=False, help="Skip bad blocks (triggers BB scan)")
    args = parser.parse_args()

    try:
        programmer = NandoProgrammer(args.port)
        print(f"Connected to {programmer.ser.port}")
    except Exception as e:
        # Error is handled in constructor
        return

    try:
        ver = programmer.get_version()
        print(f"Firmware Version: {ver}")
        
        # Configure Chip
        print("Configuring chip...")
        
        # 1. STM Params
        timings = {
            'tCS': T_CS, 'tCLS': T_CLS, 'tALS': T_ALS, 'tCLR': T_CLR, 'tAR': T_AR,
            'tWP': T_WP, 'tRP': T_RP, 'tDS': T_DS, 'tCH': T_CH, 'tCLH': T_CLH,
            'tALH': T_ALH, 'tWC': T_WC, 'tRC': T_RC, 'tREA': T_REA
        }
        stm_conf = calculate_stm_conf(timings)
        
        # 2. Build ConfCmd + HalConf
        MAIN_SIZE = 4096
        SPARE_SIZE = 256
        BLOCK_SIZE_MAIN = MAIN_SIZE * 64
        TOTAL_SIZE = 2 * 1024 * 1024 * 1024 # 2GB total (2 CEs, 1GB each)
        BB_MARK_OFF = 0 
        
        conf_packet = struct.pack('<BBIIQIB', 
            CMD_NAND_CONF,
            CHIP_HAL_PARALLEL,
            MAIN_SIZE, 
            BLOCK_SIZE_MAIN, 
            TOTAL_SIZE, 
            SPARE_SIZE,
            BB_MARK_OFF
        )
        
        # Address Cycles:
        ROW_CYCLES = 3
        COL_CYCLES = 2
        
        hal_packet = struct.pack('<BBBBBBBBBBBBBBBBBBBBBB',
            stm_conf['setupTime'], stm_conf['waitSetupTime'], stm_conf['holdSetupTime'],
            stm_conf['hiZSetupTime'], stm_conf['clrSetupTime'], stm_conf['arSetupTime'],
            ROW_CYCLES, COL_CYCLES,
            CMD_READ1, CMD_READ2, CMD_READ_SPARE, CMD_READ_ID, CMD_RESET,
            CMD_WRITE1, CMD_WRITE2, CMD_ERASE1, CMD_ERASE2,
            CMD_STATUS, CMD_SET_FEATURES,
            0, # Enable ECC Addr
            0, # Enable ECC Val
            0  # Disable ECC Val
        )
        
        full_conf = conf_packet + hal_packet
        programmer.configure_chip(full_conf)
        print("Chip configured.")

        # Action
        if args.action == "id":
            chip_id = programmer.read_id()
            print(f"Chip ID: {' '.join([hex(x) for x in chip_id])}")
        
        elif args.action == "read":
            print(f"Reading {args.len} bytes from {args.addr}...")
            data = programmer.read_page(args.addr, args.len, skip_bb=args.skip_bb, inc_spare=args.inc_spare)
            print(f"Read {len(data)} bytes.")
            print("Hex dump (first 64 bytes):")
            print(" ".join([f"{b:02X}" for b in data[:64]]))
            
        elif args.action == "erase":
            print("Erase not fully implemented in CLI demo yet.")
            pass

    finally:
        programmer.close()

if __name__ == "__main__":
    main()
