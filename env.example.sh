# Copyright (c) 2026-, Zeph Leggett.
#
# This file is part of zoompilot and is licensed under the MIT License.
# See the LICENSE.md file in the root directory for more details.
#
# Copy this file to env.sh (git ignores it) and fill in your own paths. `make setup-check` says what is missing.
# `make test-spec` needs none of them.

# Required to build an image and to test it
export EPS_STOCK_IMAGE=/path/to/your/KSD5-3210X-C-00_backup.bin   # your backup of the stock image, sha256 a7cb3861...6528c
export SH_TC=/path/to/sh-elf                                      # sh-elf gcc 15.2.0 and binutils 2.45.1: the folder with bin/sh-elf-gcc
export SH2A_EMU=/path/to/sh2a-eps-emu/sh2a_emu                    # github.com/zoompilot/sh2a-eps-emu at commit ead92b4

# For `make test-boot`, which starts the whole EPS in the emulator
export EPS_STOCK_SRAM=/path/to/your/ram.bin                       # RAM contents of your EPS
export EPS_STOCK_EEPROM=/path/to/your/dataflash.bin               # data flash contents of your EPS
export EPS_DRIVES_DIR=/path/to/your/drives                        # folder with a recorded drive, cx5_0.pkl

# Optional: second opinions in the builder. It lists the checks it skips without them.
# export EPS_CAPSTONE_PY=/path/to/venv/bin/python                 # a Python with capstone, another disassembler
# export EPS_LISTING=/path/to/your/listing.txt                    # your disassembly of the stock image: address, tab, instruction
# export EPS_DATAREFS=/path/to/your/datarefs.tsv                  # your list of the data addresses that the stock code reads and writes
# export EPS_FIX_CHECKSUMS=/path/to/your/checksum_tool.py         # another tool that checks the image's checksums
