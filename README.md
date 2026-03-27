# NANDO CLI

CLI Python standalone para o programador open-source [NANDO](https://github.com/bbogush/nand_programmer) (STM32 + TSOP-48).

Chip alvo: **TH58NVG4S0HTA20** (Kioxia/Toshiba 4-die 16 Gbit SLC NAND).

## Features

- **Standalone** — arquivo único, só depende de `pyserial`
- **Streaming** — dump direto pra disco, sem estourar RAM (suporta chips de 2 GB+)
- **Spare extraction** — dump apenas dos 256 bytes de OOB por página
- **Page viewer** — hex+ASCII dump de página individual
- **Progress** — barra de progresso com velocidade e ETA
- **Auto-detect** — fallback case-insensitive do ttyACM no Linux
- **FSMC timings** — cálculo correto dos registradores STM32 a partir do datasheet

## Uso rápido

```bash
pip install pyserial

# Info do chip (firmware version + chip ID + fabricante)
python3 nando.py info

# Dump completo 2 GB
python3 nando.py read full_dump.bin

# Dump com spare area (4352 bytes/página = 4096 data + 256 OOB)
python3 nando.py read dump_spare.bin --inc-spare

# Dump parcial (endereço + tamanho)
python3 nando.py read out.bin --addr 0x0 --length 0x100000

# Dump apenas spare/OOB
python3 nando.py spare oob_only.bin

# Hex dump de uma página
python3 nando.py page --addr 0x40000 --inc-spare
```

## Comandos

| Comando | Descrição |
|---------|-----------|
| `info` | Firmware version, chip ID, fabricante |
| `read` | Dump NAND para arquivo (streaming) |
| `spare` | Dump apenas bytes spare/OOB |
| `page` | Hex dump de uma página |

## Opções

| Flag | Descrição | Default |
|------|-----------|---------|
| `-p, --port` | Porta serial | `/dev/ttyACM0` |
| `--addr` | Endereço inicial (hex ou decimal) | `0` |
| `--length` | Bytes a ler | Chip inteiro (2 GB) |
| `--skip-bb` | Pular bad blocks (firmware BBT, max 20) | Desabilitado |
| `--inc-spare` | Incluir 256 bytes spare por página | Desabilitado |

## Chip: TH58NVG4S0HTA20

| Parâmetro | Valor |
|-----------|-------|
| Page size | 4096 + 256 spare = 4352 bytes |
| Block size | 64 páginas = 256 KB |
| Total | 2 GB (2 CE × 1 GB) |
| Interface | 8-bit parallel NAND |
| Dies | 4 internos (2 por CE pin) |

## Hardware

Requer o programador NANDO conectado via USB (aparece como `/dev/ttyACM0`).

Adaptador TSOP-48 compatível com TL866. Alimentação 3.3V.

```bash
# Se "Permission denied":
sudo usermod -aG dialout $USER
# Relogar
```

## Limitações

- **Somente leitura** — write/erase/verify não implementados (constantes definidas, sem handler)
- **Sem HW ECC** — flag não exposta na CLI
- **Bad block table** — firmware limitado a 20 bad blocks

## Estrutura

```
nando-cli/
├── nando.py                     # CLI principal (standalone)
├── firmware/
│   └── nand_programmer-master/  # Firmware STM32 + Qt app upstream (v3.3)
├── datasheets/
│   └── DST_TH58NVG4S0HTA20-TDE_EN_35700.pdf
├── archive/
│   ├── nand_driver.py           # Protótipo inicial (superseded)
│   └── nando_cli_old.py         # Primeira versão (superseded)
└── docs/
    └── README_original.md
```

## Licença

CLI: uso pessoal.
Firmware upstream (`nand_programmer-master/`): GPLv3 — ver [LICENSE.txt](firmware/nand_programmer-master/LICENSE.txt).
