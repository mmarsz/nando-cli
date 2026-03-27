#!/usr/bin/env python3
import serial
import struct
import argparse
import sys
import time
import math

# --- Constants from cmd.h ---
CMD_NAND_READ_ID     = 0x00
CMD_NAND_READ        = 0x02
CMD_NAND_CONF        = 0x06

RESP_DATA   = 0x00
RESP_STATUS = 0x01

STATUS_OK        = 0x00
STATUS_ERROR     = 0x01
STATUS_BB        = 0x02
STATUS_BB_SKIP   = 0x04
STATUS_PROGRESS  = 0x05

CHIP_HAL_PARALLEL = 0

class NandParams:
    """Stores NAND parameters and geometric info."""
    def __init__(self):
        # Geometric
        self.page_size = 0x1000
        self.block_size = 0x40000
        self.total_size = 0x40000000  # 1GB per CE (chip reports 0xD3 = 8Gbit)
        self.spare_size = 0x100
        self.bb_mark_offset = 0x00
        
        # Timings (ns)
        self.t_cs = 20
        self.t_cls = 12
        self.t_als = 12
        self.t_clr = 10
        self.t_ar = 10
        self.t_wp = 12
        self.t_rp = 12
        self.t_ds = 12
        self.t_ch = 5
        self.t_clh = 5
        self.t_alh = 5
        self.t_wc = 25
        self.t_rc = 25
        self.t_rea = 20
        
        # Cycles
        self.row_cycles = 3
        self.col_cycles = 2
        
        # Commands
        self.read1_cmd = 0x00
        self.read2_cmd = 0x30
        self.read_spare_cmd = 0x00 # Not used/optional
        self.read_id_cmd = 0x90
        self.reset_cmd = 0xFF # Default standard
        self.write1_cmd = 0x80
        self.write2_cmd = 0x10
        self.erase1_cmd = 0x60
        self.erase2_cmd = 0xD0
        self.status_cmd = 0x70
        
        # ECC (Disabled for now as per simple read)
        self.enable_hw_ecc_addr = 0
        self.enable_hw_ecc_value = 0
        self.disable_hw_ecc_value = 0

    def calculate_stm_params(self):
        """Calculates STM32 FSMC timing parameters based on NAND timings."""
        # Based on ParallelChipInfo::chipInfoToStmParams
        t_hclk = 13.88 # 1 / 72MHz in ns
        tsu_d_noe = 25
        
        # Setup Time
        # (SET + 1) * tHCLK >= max(tCS, tCLS, tALS, tCLR, tAR) - tWP
        max_setup = max(self.t_cs, self.t_cls, self.t_als, self.t_clr, self.t_ar)
        setup_time = (max_setup - self.t_wp) / t_hclk - 1
        setup_time = math.ceil(setup_time) if setup_time > 0 else 1
        
        # Wait Setup Time
        # (WAIT + 1) * tHCLK >= max(tWP, tRP)
        wait_setup_1 = (max(self.t_wp, self.t_rp) / t_hclk) - 1
        
        # (WAIT + 1) * tHCLK >= tREA + tsuD_NOE
        wait_setup_2 = ((self.t_rea + tsu_d_noe) / t_hclk) - 1
        
        wait_setup = max(wait_setup_1, wait_setup_2)
        wait_setup_time = math.ceil(wait_setup) if wait_setup > 0 else 0
        
        # HiZ Setup Time
        # (HIZ + 1) * tHCLK >= max(tCH, tALS, tCLS) + (tWP - tDS)
        max_hiz = max(self.t_ch, self.t_als, self.t_cls)
        hiz_setup = (max_hiz + (self.t_wp - self.t_ds)) / t_hclk - 1
        hiz_setup_time = math.ceil(hiz_setup) if hiz_setup > 0 else 0
        
        # Hold Setup Time
        # (HOLD + 1) * tHCLK >= max(tCH, tCLH, tALH)
        max_hold = max(self.t_ch, self.t_clh, self.t_alh)
        hold_setup = (max_hold / t_hclk) - 1
        hold_setup_time = math.ceil(hold_setup) if hold_setup > 0 else 2
        
        # Cycle verification
        # ((WAIT + 1) + (HOLD + 1) + (SET + 1)) * tHCLK >= max(tWC, tRC)
        while True:
            cycle_time = ((setup_time + 1) + (wait_setup_time + 1) + (hold_setup_time + 1)) * t_hclk
            if cycle_time >= max(self.t_wc, self.t_rc):
                break
            setup_time += 1
            
        # AR Setup Time
        # t_ar = (TAR + SET + 4) * THCLK => TAR = t_ar/THCLK - 4 - SET
        ar_setup = (self.t_ar / t_hclk) - 4 - setup_time
        ar_setup_time = math.ceil(ar_setup) if ar_setup > 0 else 0
        
        # CLR Setup Time
        clr_setup = (self.t_clr / t_hclk) - 4 - setup_time
        clr_setup_time = math.ceil(clr_setup) if clr_setup > 0 else 0
        
        return {
            "setupTime": int(setup_time),
            "waitSetupTime": int(wait_setup_time),
            "holdSetupTime": int(hold_setup_time),
            "hiZSetupTime": int(hiz_setup_time),
            "clrSetupTime": int(clr_setup_time),
            "arSetupTime": int(ar_setup_time)
        }

    def get_hal_conf(self):
        stm = self.calculate_stm_params()
        
        # ParallelChipConf structure (packed)
        # 6 bytes timings
        # 2 bytes cycles (row, col)
        # 10 bytes commands
        # 2 bytes set features (?) - Code used status cmd for set features in example?
        # 3 bytes ECC
        
        # Structure from ParallelChipInfo.cpp:
        # uint8_t setupTime;
        # uint8_t waitSetupTime;
        # uint8_t holdSetupTime;
        # uint8_t hiZSetupTime;
        # uint8_t clrSetupTime;
        # uint8_t arSetupTime;
        # uint8_t rowCycles;
        # uint8_t colCycles;
        # uint8_t read1Cmd;
        # uint8_t read2Cmd;
        # uint8_t readSpareCmd;
        # uint8_t readIdCmd;
        # uint8_t resetCmd;
        # uint8_t write1Cmd;
        # uint8_t write2Cmd;
        # uint8_t erase1Cmd;
        # uint8_t erase2Cmd;
        # uint8_t statusCmd;
        # uint8_t setFeaturesCmd;
        # uint8_t enableEccAddr;
        # uint8_t enableEccValue;
        # uint8_t disableEccValue;
        
        # Note: In C++ code, setFeaturesCmd was assigned params[CHIP_PARAM_STATUS_CMD] ??
        # conf.setFeaturesCmd = static_cast<uint8_t>(params[CHIP_PARAM_STATUS_CMD]); 
        # I will assume that was a copy paste in source or just standard.
        
        return struct.pack('BBBBBBBBBBBBBBBBBBBBBB',
            stm['setupTime'], stm['waitSetupTime'], stm['holdSetupTime'],
            stm['hiZSetupTime'], stm['clrSetupTime'], stm['arSetupTime'],
            self.row_cycles, self.col_cycles,
            self.read1_cmd, self.read2_cmd, self.read_spare_cmd, self.read_id_cmd,
            self.reset_cmd, self.write1_cmd, self.write2_cmd,
            self.erase1_cmd, self.erase2_cmd, self.status_cmd,
            self.status_cmd, # Using status cmd for setFeatures as per C++ source
            self.enable_hw_ecc_addr, self.enable_hw_ecc_value, self.disable_hw_ecc_value
        )


class NandoProgrammer:
    def __init__(self, port, baud_rate=115200):
        self.port = port
        self.baud_rate = baud_rate
        self.ser = None

    def connect(self):
        try:
            self.ser = serial.Serial(self.port, self.baud_rate, timeout=1)
            time.sleep(0.5)
            self.flush()
            print(f"Connected to {self.port}")
        except serial.SerialException as e:
            print(f"Error opening port {self.port}: {e}")
            sys.exit(1)

    def disconnect(self):
        if self.ser and self.ser.is_open:
            self.ser.close()

    def flush(self):
        if self.ser and self.ser.is_open:
            self.ser.reset_input_buffer()
            self.ser.reset_output_buffer()

    def _read_exact(self, count):
        data = self.ser.read(count)
        if len(data) != count:
            raise TimeoutError(f"Wanted {count} bytes, got {len(data)}")
        return data

    def configure_chip(self):
        """Configures the programmer with the hardcoded chip parameters."""
        print("Configuring programmer for TH58NVG4S0HTA20...")
        params = NandParams()
        hal_conf = params.get_hal_conf()
        
        # ConfCmd Structure:
        # Cmd cmd (code=0x06)
        # uint8_t hal
        # uint32_t pageSize
        # uint32_t blockSize
        # uint64_t totalSize
        # uint32_t spareSize
        # uint8_t bbMarkOff
        
        conf_header = struct.pack('<BBIIQIB',
            CMD_NAND_CONF,
            CHIP_HAL_PARALLEL,
            params.page_size,
            params.block_size,
            params.total_size,
            params.spare_size,
            params.bb_mark_offset
        )
        
        # Send Header + HAL Layout
        self.ser.write(conf_header + hal_conf)
        
        # Expect response (confChipCb just waits for result logic)
        # Usually returns a packet.
        try:
            while True:
                header = self._read_exact(2)
                code, info = struct.unpack('BB', header)
                if code == RESP_STATUS:
                    if info == STATUS_OK:
                        print("Configuration Successful.")
                        return True
                    else:
                        print(f"Configuration Failed with status: {info}")
                        return False
                elif code == RESP_DATA:
                    # Ignore data packets if any (shouldn't be)
                    self.ser.read(info)
        except Exception as e:
            print(f"Configuration timed out or failed: {e}")
            return False

    def detect_chip(self):
        self.flush()
        self.ser.write(struct.pack('B', CMD_NAND_READ_ID))
        print("Detecting chip...")
        resp_data = bytearray()
        
        start_time = time.time()
        while time.time() - start_time < 2:
            try:
                header_bytes = self._read_exact(2)
                code, info = struct.unpack('BB', header_bytes)
                
                if code == RESP_DATA:
                    data = self._read_exact(info)
                    resp_data.extend(data)
                    if len(resp_data) >= 6:
                        break
                elif code == RESP_STATUS:
                    if info != STATUS_OK:
                        print(f"Device returned error: {info}")
                        return None
                    else:
                        break
            except TimeoutError:
                continue
                
        if len(resp_data) >= 6:
            chip_id = resp_data[:6]
            print(f"Chip ID: {chip_id.hex().upper()}")
            return chip_id
        else:
            print("Failed to receive full Chip ID")
            return None

    def read_flash(self, start_addr, length, output_file, skip_bb=True, inc_spare=False):
        # Configure first!
        if not self.configure_chip():
            return
            
        self.flush()
        flags = 0
        if skip_bb: flags |= 1
        if inc_spare: flags |= 2
        
        cmd_struct = struct.pack('<BQQB', CMD_NAND_READ, start_addr, length, flags)
        self.ser.write(cmd_struct)
        
        print(f"Reading {length} bytes from 0x{start_addr:X} to {output_file}...")
        
        start_time = time.time()
        last_print = 0
        
        with open(output_file, 'wb') as f:
            total_read = 0
            
            while total_read < length:
                try:
                    header_bytes = self.ser.read(2)
                    if len(header_bytes) < 2:
                        continue 
                        
                    code, info = struct.unpack('BB', header_bytes)
                    
                    if code == RESP_DATA:
                        chunk_len = info
                        data = self._read_exact(chunk_len)
                        f.write(data)
                        total_read += chunk_len
                        
                        # Progress Update
                        now = time.time()
                        if now - last_print > 0.5 or total_read == length:
                            elapsed = now - start_time
                            speed = (total_read / 1024) / elapsed if elapsed > 0 else 0
                            percent = (total_read / length) * 100
                            # ETA 
                            eta = (length - total_read) / (speed * 1024) if speed > 0 else 0
                            
                            bar_len = 30
                            filled = int(bar_len * percent / 100)
                            bar = '#' * filled + '-' * (bar_len - filled)
                            
                            sys.stdout.write(f"\r[{bar}] {percent:.1f}% | {total_read}/{length} B | {speed:.1f} KB/s | ETA: {eta:.0f}s")
                            sys.stdout.flush()
                            last_print = now
                            
                    elif code == RESP_STATUS:
                        if info == STATUS_OK:
                            print("\n\nRead Complete.")
                            break
                        elif info == STATUS_PROGRESS:
                            # Firmware sends its own progress, but we calculate our own mostly.
                            # Consume the progress packet (8 bytes)
                            self._read_exact(8) 
                        elif info == STATUS_BB:
                            bb_data = self._read_exact(12)
                            addr, size = struct.unpack('<QI', bb_data)
                            sys.stdout.write(f"\n[!] Bad Block at 0x{addr:X} (Size: {size})\n")
                        elif info == STATUS_BB_SKIP:
                             bb_data = self._read_exact(12)
                             addr, size = struct.unpack('<QI', bb_data)
                             sys.stdout.write(f"\n[i] Skipped Bad Block at 0x{addr:X}\n")
                        elif info == STATUS_ERROR:
                            err = self._read_exact(1)[0]
                            print(f"\nError from device: {err}")
                            return False
                except Exception as e:
                    print(f"\nRead Error: {e}")
                    return False
                    
        return True

def main():
    parser = argparse.ArgumentParser(description="NANDO CLI Tool - Adapted for TH58NVG4S0HTA20")
    parser.add_argument("port", help="Serial port (e.g., /dev/ttyACM0)")
    subparsers = parser.add_subparsers(dest="command", required=True)
    
    subparsers.add_parser("detect", help="Detect Chip ID")
    
    read_parser = subparsers.add_parser("read", help="Read Flash to file")
    read_parser.add_argument("file", help="Output filename")
    read_parser.add_argument("--addr", type=lambda x: int(x, 0), default=0, help="Start address (default 0)")
    read_parser.add_argument("--len", type=lambda x: int(x, 0), default=0x80000000, help="Length (default: 2GB)")
    read_parser.add_argument("--no-skip-bb", action="store_true", help="Do not skip bad blocks")
    read_parser.add_argument("--inc-spare", action="store_true", help="Include spare area in read")

    args = parser.parse_args()
    
    programmer = NandoProgrammer(args.port)
    programmer.connect()
    
    if args.command == "detect":
        programmer.detect_chip()
        
    elif args.command == "read":
        programmer.read_flash(args.addr, args.len, args.file, skip_bb=not args.no_skip_bb, inc_spare=args.inc_spare)
        
    programmer.disconnect()

if __name__ == "__main__":
    main()
