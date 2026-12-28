#!/usr/bin/env python3
"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Boots a finished image from reset, with all of the unit's peripherals and the CAN frames of a recorded drive, and checks that the unit
would accept it. About a minute.

  boot_check.py IMAGE

  1. The image as built: the start-up checksum passes, the background CRCs over 0xC000-0xFFFF and 0x10000-0x1FFDF pass, the software ID
     (diagnostic read F188) comes back, the stock code calls both of our entries, and nothing runs from erased flash.
  2. One bit wrong in each part of our code or in the calibration: the start-up checksum has to refuse the image.
  3. One bit wrong in 0x10000-0x1FFDF with the start-up checksum made right again: the background CRC has to raise its fault.

Needs SH2A_EMU, EPS_STOCK_SRAM, EPS_STOCK_EEPROM and EPS_DRIVES_DIR (env.example.sh). Exit 1 if a check fails.
"""
import contextlib
import io
import os
import struct
import sys
import tempfile

# Addresses in the stock firmware
APP_START = 0x5D0F8                        # start of the application, after the boot block's wait for a tester
SUM_OK, SUM_BAD = 0x5D0F6, 0x5D0F2         # start-up checksum: matched, or going back to add up again, for ever
CRC_A, CRC_B = 0x5C2FC, 0x5C3F0            # background CRC of a block done, remainder in r10 / r1
CRC_FAULT = 0x5C0B8                        # sets bit 0x20000000 of the fault word
CRC_REMAINDER = 0xC704DD7B                 # what a CRC-32 leaves over data that ends in its own CRC
MAIN_HOOK, ENGAGE_HOOK = 0x490CC, 0x48C00  # the two words that point at our entries
SUM_BLOCK, SUM_WORD = (0xC000, 0x5FF80), 0x5FF80
CRC_BLOCK, CRC_WORD = (0x10000, 0x1FFE0), 0x1FFE4
ID_LETTER = 0x37F17                        # the letter in the software ID KSD5+3210X+?+00
ID_REQUEST, ID_REPLY = 0x730, 0x738        # diagnostic CAN IDs
SECONDS = 22                               # the drive turns lane keep on after 19 s, which is when the main entry is first called
PARTS = {"controller": 0x4C000, "engage routine's entry": 0x4BB50, "safety checks (0x5B1DC)": 0x5B1EC, "safety checks (0x479F0)": 0x47A00,
         "raised torque": 0x574C0, "calibration": 0x4F10C}


def env(name):
  return os.environ.get(name) or sys.exit(f"set {name} (env.example.sh)")


def emulator():
  sys.path.insert(0, env("SH2A_EMU"))
  import boot
  import periph
  import replay
  return boot, periph, replay


def with_checksums(img, crc=True):
  """the image with its start-up checksum made right again, and the CRC of 0x10000-0x1FFDF too unless crc=False"""
  img = bytearray(img)
  if crc:
    lo, hi = CRC_BLOCK
    rest = 0xFFFFFFFF
    for byte in img[lo:hi]:
      rest ^= byte << 24
      for _ in range(8):
        rest = rest << 1 ^ (0x104C11DB7 if rest >> 31 else 0)
    struct.pack_into(">I", img, CRC_WORD, rest ^ 0xFFFFFFFF)
  lo, hi = SUM_BLOCK
  struct.pack_into(">H", img, SUM_WORD, sum(struct.unpack_from(f">{(hi - lo) // 2}H", img, lo)) & 0xFFFF)
  return img


def start_replay(path, seconds, stops, extra_frames=()):
  """the emulator's replay of the drive with this image. extra_frames: [(second, CAN ID, data)]. -> (runner, sent frames, end time)"""
  _, _, replay = emulator()
  a = replay.make_parser().parse_args([os.path.join(env("EPS_DRIVES_DIR"), "cx5_0.pkl"), "--target", "mazda-cx5", "--img", path,
                                       "--sram-init", env("EPS_STOCK_SRAM"), "--eeprom", env("EPS_STOCK_EEPROM"), "--start", "0", "--dur", str(seconds)])
  fill = replay.fill_capture_gaps

  def with_extra(frames, *args, **kw):
    frames, holes = fill(frames, *args, **kw)
    return sorted(frames + [(int(t * replay.F), i, False, False, d, "extra") for t, i, d in extra_frames], key=lambda f: f[0]), holes
  replay.fill_capture_gaps = with_extra
  try:
    with contextlib.redirect_stdout(io.StringIO()):
      b, _m, _can, sent, _sens, _d = replay.setup(a, list(stops))
  finally:
    replay.fill_capture_gaps = fill
  return b, sent, a.boot + seconds


def run(b, end, on_stop):
  """run to `end` seconds, or until on_stop(pc, seconds) returns True"""
  _, _, replay = emulator()
  while b.m.now() < end * replay.F:
    r = b.run(10**12, min(int(end * replay.F), b.m.now() + replay.F // 4), on_stop=lambda bb, pc: not on_stop(pc, bb.m.now() / replay.F))
    if r != "virtual-time budget reached":
      return


def reply(sent):
  """the text in the answer to the ID request (ISO-TP), or None"""
  text = b""
  for _, _, mailbox in sent:               # ID << 2 in bytes 0 and 1, the data in bytes 6 to 13
    if struct.unpack_from(">H", mailbox)[0] >> 2 == ID_REPLY:
      d = bytes(mailbox)[6:14]
      text = d[2:] if d[0] >> 4 == 1 else text + d[1:] if d[0] >> 4 == 2 else text
  return text[3:].rstrip(b"\0").decode("ascii", "replace") if text[:3] == bytes.fromhex("62f188") else None


def as_built(path, img):
  main_entry, engage_entry = (struct.unpack_from(">I", img, a)[0] for a in (MAIN_HOOK, ENGAGE_HOOK))
  stops = (APP_START, SUM_OK, SUM_BAD, CRC_A, CRC_B, CRC_FAULT, main_entry, engage_entry)
  # the ID request, then the tester's "send the rest", repeated because nothing here waits for the unit's first frame
  ask = [(2., ID_REQUEST, bytes.fromhex("0322F18800000000"))]
  ask += [(2.005 + .05 * k, ID_REQUEST, bytes.fromhex("3000000000000000")) for k in range(7)]
  b, sent, end = start_replay(path, SECONDS, stops, ask)
  ran, count, wrong_crc = b.cpu.cov_on(0x60000), dict.fromkeys(stops, 0), []

  def on_stop(pc, _t):
    count[pc] += 1
    if pc in (CRC_A, CRC_B) and b.cpu.s.r[10 if pc == CRC_A else 1] != CRC_REMAINDER:
      wrong_crc.append(pc)
  run(b, end, on_stop)
  erased = [hex(2 * i) for i in range(len(ran)) if ran[i] and img[2 * i:2 * i + 2] == b"\xff\xff"]
  want = f"KSD5+3210X+{chr(img[ID_LETTER])}+00"
  yield "start-up checksum accepted", count[SUM_OK] == 1 and not count[SUM_BAD], f"at {hex(APP_START)}"
  yield "background CRCs accepted", count[CRC_A] and count[CRC_B] and not wrong_crc and not count[CRC_FAULT], f"{count[CRC_A]} and {count[CRC_B]} rounds"
  yield "software ID reads back", reply(sent) == want, reply(sent)
  yield "both of our entries called", count[main_entry] and count[engage_entry], f"{count[main_entry]} and {count[engage_entry]} times"
  yield "nothing runs from erased flash", not erased, f"{sum(map(bool, ran))} addresses ran {erased[:4] or ''}"


def refused_at_start(path):
  """True if the start-up checksum refuses the image, over and over, and the application never gets past it"""
  boot, periph, _ = emulator()
  periph.EEPROM_IMAGE, periph.EEPROM_ERASED_READ = open(env("EPS_STOCK_EEPROM"), "rb").read(), 0xFF
  b, seen = boot.Boot(path, target="mazda-cx5", sram_path=env("EPS_STOCK_SRAM"), stops=[SUM_OK, SUM_BAD]), []

  def on_stop(pc, _t):
    seen.append(pc)
    return pc == SUM_OK or len(seen) == 3
  run(b, 1., on_stop)
  return seen == [SUM_BAD] * 3


def crc_fault(path):
  """the second at which the background CRC raises its fault, or None"""
  b, _, end = start_replay(path, 10, (SUM_BAD, CRC_FAULT))
  seen = []

  def on_stop(pc, t):
    seen.append((pc, t))
    return True
  run(b, end, on_stop)
  return seen[0][1] if seen and seen[0][0] == CRC_FAULT else None


def main():
  if len(sys.argv) != 2 or sys.argv[1].startswith("-"):
    sys.exit(__doc__.split("\n\n", 1)[1].strip())
  img, failed = open(sys.argv[1], "rb").read(), 0

  def report(name, ok, detail=""):
    nonlocal failed
    failed += not ok
    print(f"  {'PASS' if ok else 'FAIL'} {name}  {detail}", flush=True)
  for row in as_built(sys.argv[1], img):
    report(*row)
  with tempfile.TemporaryDirectory() as tmp:
    path = os.path.join(tmp, "wrong.bin")

    def wrong(at, seal=False):
      bad = bytearray(img)
      bad[at] ^= 1
      with open(path, "wb") as f:
        f.write(with_checksums(bad, crc=False) if seal else bad)
      return path
    for name, at in PARTS.items():
      report(f"a wrong bit in the {name} is refused at start", refused_at_start(wrong(at)), hex(at))
    t = crc_fault(wrong(0x15000, seal=True))
    report("a wrong bit in 0x10000-0x1FFDF is found by the background CRC", t is not None, f"0x15000, after {t and round(t, 1)} s")
  print(f"boot_check: {'FAIL' if failed else 'PASS'}")
  return int(failed > 0)


if __name__ == "__main__":
  sys.exit(main())
