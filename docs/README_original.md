# NANDO CLI - NAND Programmer Tool

CLI tool for TH58NVG4S0HTA20 NAND flash programmer.

## Requirements

- Python 3
- pyserial: `pip install pyserial`
- NANDO hardware connected via USB (appears as `/dev/ttyACM0` on Linux)

## Usage

### Get chip info
```bash
python3 nando.py info
```

### Full 2GB dump
```bash
python3 nando.py read full_dump.bin
```

### Custom read (specify address and length)
```bash
python3 nando.py read output.bin --addr 0x0 --length 0x100000
```

### Read with spare area (OOB data)
```bash
python3 nando.py read dump_with_spare.bin --inc-spare
```

### Skip bad blocks during read
```bash
python3 nando.py read dump_clean.bin --skip-bb
```
**Note**: Firmware BBT limited to 20 bad blocks.

### Hex dump a single page
```bash
python3 nando.py page --addr 0x0
python3 nando.py page --addr 0x40000 --inc-spare
```

## Options

- `-p, --port`: Serial port (default: `/dev/ttyACM0`)
- `--addr`: Start address in hex or decimal (default: `0`)
- `--length`: Bytes to read (default: full 2GB chip)
- `--skip-bb`: Skip bad blocks (triggers firmware BBT scan)
- `--inc-spare`: Include 256-byte spare/OOB area per page

## Chip Parameters (TH58NVG4S0HTA20)

- **Page**: 4096 bytes (+ 256 spare)
- **Block**: 64 pages = 256KB
- **Total**: 2GB (2 chip enables × 1GB each)

## Permissions

If you get "Permission denied":
```bash
sudo usermod -aG dialout $USER
# Log out and back in
```

## Files

- **`nando.py`** - Main CLI tool (standalone, no dependencies on other files)
- **`nando_cli_old.py`** - Legacy version (reference only)
- **`nand_driver.py`** - Alternative bare implementation (not used by nando.py)
- **`nand_programmer-master/`** - Firmware/hardware project (not needed for CLI)
