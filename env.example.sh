# Copyright (c) 2026-, Zeph Leggett.
#
# This file is part of zoompilot and is licensed under the MIT License.
# See the LICENSE.md file in the root directory for more details.
#
# Copy to env.sh (ignored by git), fill in your own paths, then `. ./env.sh`. See README "Inputs".
R=$(cd "$(dirname "${BASH_SOURCE[0]:-$0}")" && pwd)
export EPS_SPEC_DIR=$R/spec30                       # spec revision 3.2 (V5.2); always set it. V6: V6=1 and $R/spec60
export EPS_STOCK_IMAGE=/path/to/your/KSD5-3210X-C-00_backup.bin   # required, sha256 a7cb3861...6528c
export SH_TC=/path/to/sh-elf/install                # sh-elf gcc + binutils prefix (bin/sh-elf-gcc ...)
# SH-2A emulator: the builder's review step (check 4.18) and every emulator run
# git clone https://github.com/zoompilot/sh2a-eps-emu && git -C sh2a-eps-emu checkout ead92b4
export SH2A_EMU=/path/to/sh2a-eps-emu/sh2a_emu      # SH-2A emulator, pinned at ead92b4
export EPS_STOCK_SRAM=/path/to/your/sram_seed.bin   # RAM seed image for the emulator, from your own unit
export EPS_STOCK_EEPROM=/path/to/your/dataflash.bin # data-flash image, from your own unit
export EPS_DRIVES_DIR=/path/to/your/drives          # replay segments 279.pkl, cx5_0.pkl, 29a.pkl
# export EPS_PLANT_CACHE=/path/to/plant/cache       # recorded drive windows for verify/closedloop87_29 (windows.json, grid/)
# export EPS_STUDY_DIR=/path/to/study               # proof 8.10 study scripts and tester windows (private, see README)
# optional second opinions
export EPS_CAPSTONE_PY=/path/to/venv/bin/python     # python with capstone (builder check 4.19)
# export EPS_LISTING=/path/to/your/listing.txt      # your own disassembly (builder 3.4/3.5/3.7/3.9/3.10, loop.py widths)
# export EPS_DATAREFS=/path/to/your/datarefs.tsv
# export EPS_FIX_CHECKSUMS=/path/to/independent/checksum_tool.py
