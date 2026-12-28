"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The names of the places an image may differ from stock. Every changed byte belongs to exactly one of them.
"""
MAIN_HOOK, ENGAGE_HOOK = "main hook literal", "engage hook literal"
CODE1, RODATA1, TAIL = "region 1 code", "region 1 read-only data", "region 1 tail"
CODE2, RODATA2 = "region 2 code", "region 2 read-only data"
CODE3, RODATA3 = "region 3 code", "region 3 read-only data"
CODE4 = "region 4 code"
MAIN_CAL, ENABLE_BLOCK, TORQUE_BLOCK = "main calibration", "enable block", "torque block"
APP_TABLE, MON_TABLE = "torque limit table", "torque limit table (monitor copy)"
SOFTWARE_ID, LETTER, TRANSMIT_ID = "software ID", "part number letter", "transmit ID"
CRC_A_WORD, CRC_B_WORD, SUM_WORD = "CRC-32 A word", "CRC-32 B word", "16-bit sum word"

ALWAYS = frozenset({MAIN_HOOK, ENGAGE_HOOK, CODE1, RODATA1, TAIL, CODE2, RODATA2, CODE3, RODATA3, CODE4, MAIN_CAL,
                    ENABLE_BLOCK,
                    TORQUE_BLOCK, SOFTWARE_ID, TRANSMIT_ID, CRC_A_WORD, CRC_B_WORD, SUM_WORD})
RAISED_TABLE = frozenset({APP_TABLE, MON_TABLE})          # variant R only
