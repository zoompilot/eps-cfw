"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Step 6: write the new bytes into a copy of the stock image, then compute the checksums again.
"""
import struct

import change_sites as AT
import limit_tables as LT
from check_log import BuildError
from seals import CRC_A, CRC_B, SEAL_ORDER, SUM, seal
from stock_image import BOOT_END, CR


class WriteAndSeal:
  def put(self, name, addr, data, expect_old):
    """Write one site. Refused inside the boot block, over a protected range, or if the bytes there are not the expected ones."""
    if addr < BOOT_END:
      raise BuildError(f"refused: {name} would write {addr:#x}, inside the boot block 0x0000-0x7FFF")
    for lo, hi, what in self.protected:
      if addr < hi and lo < addr + len(data):
        raise BuildError(f"refused: {name} {addr:#x}..{addr + len(data) - 1:#x} overlaps protected {what}")
    old = bytes(self.img[addr:addr + len(data)])
    if old != expect_old:
      raise BuildError(f"refused: {name} at {addr:#x}: original bytes {old.hex()[:32]} not {expect_old.hex()[:32]}")
    self.img[addr:addr + len(data)] = data
    self.sites.append((name, addr, len(data), old, bytes(data)))

  def put_erased(self, name, addr, data):
    self.put(name, addr, data, b"\xff" * len(data))

  def step6_write(self):
    self.log("step 6: write and seal")
    C = self.C
    self.img, self.sites = bytearray(self.stock), []          # sites: (name, address, length, old bytes, new bytes)
    self.put(AT.MAIN_HOOK, C.HOOK_LITERAL, struct.pack(">I", self.entries["main"]), struct.pack(">I", C.LKAS_OUTPUT))
    self.put(AT.ENGAGE_HOOK, C.SEED_HOOK_LITERAL, struct.pack(">I", self.entries["engage"]),
             struct.pack(">I", C.SEED_HOOK_STOCK))
    self.write_regions()
    if self.variant == "R":                                   # speeds and limits, 36 bytes, in the table and in its copy
      raised, stock = LT.table_bytes(C.ROM_R_AXIS, C.ROM_R_VALS), LT.table_bytes(C.STOCK_LIM_AXIS, C.STOCK_LIM_VALS)
      self.put(AT.APP_TABLE, LT.APP_AXIS, raised, stock)
      self.put(AT.MON_TABLE, LT.MON_AXIS, raised, stock)
    self.put(AT.SOFTWARE_ID, C.SWID_PATCH_ADDR, bytes([C.SWID_PATCH_BYTE]), bytes([C.SWID_STOCK_BYTE]))
    if self.a.letter != LT.LETTER_STOCK:
      self.put(AT.LETTER, LT.LETTER_AT, self.a.letter.encode(), LT.LETTER_STOCK.encode())
    self.put(AT.TRANSMIT_ID, C.TX_ID_SITE, C.TX_ID_PATCH, C.TX_ID_STOCK)

    words = ((AT.CRC_A_WORD, CRC_A[2], 4), (AT.CRC_B_WORD, CRC_B[2], 4), (AT.SUM_WORD, SUM[2], 2))
    before = [bytes(self.img[a:a + n]) for _, a, n in words]
    seal(self.img, SEAL_ORDER)
    self.sites += [(name, a, n, old, bytes(self.img[a:a + n])) for (name, a, n), old in zip(words, before)]
    self.ok("6.1", f"{len(self.sites)} sites written over their expected stock bytes, checksums computed again",
            ", ".join(name for name, *_ in self.sites))

  def write_regions(self):
    """The four regions, region 1's tail and the three calibration blocks. cave_regions.place, which every emulator loader
    uses too, must put the same bytes at the same places."""
    C, r2, r3, r4 = self.C, self.r2, self.r3, self.r4
    regions = [(CR.R1_ORG, self.cave_blob), (CR.R2_ORG, r2.blob), (r3.code[0], r3.blob), (CR.R4_ORG, r4.blob)]
    blocks = [(C.CAL_ADDR, self.cal_blob), (CR.CAL53_ADDR, self.cal53_blob), (CR.CAL6_ADDR, self.cal6_blob)]
    try:
      placed = CR.place(self.stock, regions, blocks)
    except CR.CaveRegionError as e:
      raise BuildError(f"refused: cave_regions.place: {e}")
    code = self.text[1] - self.text[0]
    self.put_erased(AT.CODE1, self.text[0], self.cave_blob[:code])
    self.put_erased(AT.RODATA1, self.text[1], self.cave_blob[code:self.rodata[1] - self.text[0]])
    self.put_erased(AT.TAIL, self.tail[0], self.tail_blob())  # the erased bytes before it belong to no site
    self.put_erased(AT.MAIN_CAL, C.CAL_ADDR, self.cal_blob)
    for r, name, rodata_name in ((r2, AT.CODE2, AT.RODATA2), (r3, AT.CODE3, AT.RODATA3)):
      org, n = r.code[0], r.code[1] - r.code[0]
      self.put_erased(name, org, r.blob[:n])
      if len(r.blob) > n:
        self.put_erased(rodata_name, org + n, r.blob[n:])
    self.put_erased(AT.CODE4, CR.R4_ORG, r4.blob)
    self.put_erased(AT.ENABLE_BLOCK, CR.CAL53_ADDR, self.cal53_blob)
    self.put_erased(AT.TORQUE_BLOCK, CR.CAL6_ADDR, self.cal6_blob)
    for at, data in regions + blocks:
      if placed[at:at + len(data)] != self.img[at:at + len(data)]:
        raise BuildError(f"refused: the builder's placement differs from cave_regions.place at "
                         f"{at:#x}..{at + len(data) - 1:#x}")
