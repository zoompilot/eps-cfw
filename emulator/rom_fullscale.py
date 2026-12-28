#!/usr/bin/env python3
"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The factory's own torque limit in a finished image, at every speed. If our code ever asked for far too much, the stock limit table is what
still holds the torque, and the stock monitor compares the result with a second copy of that table. The image raises both tables, so this
checks that they still agree and still cut. About 45 s.

  rom_fullscale.py IMAGE [--plant]
    --plant   one word of the monitor's copy is changed first: the check has to fail

The whole firmware replays a recorded drive in the emulator. Once lane keep is on, every call of the stock torque stage lkas_output (0x4A43A)
gets a request of +32767, later -32767, and a speed from 0 to 300 km/h in steps of 0.5, each held for two calls. Then, on every call:
  - the limit the stock code looked up is the one its table gives for that speed (line_stock);
  - the torque after the limit is exactly that limit, with the right sign, and nothing is added after it;
  - the stock monitor finds nothing wrong, and lane keep stays on.
Afterwards the drive goes on for a second without forced values, and the monitor still has to be quiet.

Needs SH2A_EMU, EPS_STOCK_SRAM, EPS_STOCK_EEPROM and EPS_DRIVES_DIR (env.example.sh). Exit 1 if the check fails.
"""
import collections
import os
import struct
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import boot_check as B  # noqa: E402

LKAS_OUTPUT, MONITOR = 0x4A43A, 0x1D200                    # the stock torque stage and the monitor that checks it
APP_TABLE, MONITOR_TABLE = (0x5665A, 0x5666C), (0x1D11A, 0x1D12C)      # speeds, limits: nine words each
LK_STATE, SPEED, REQUEST = 0xFFF85C20, 0xFFF8A13E, 0xFFF85094
SPEED_USED, LIMIT, LIMITED, FINAL = 0xFFF8504C, 0xFFF8504E, 0xFFF85038, 0xFFF8503C
MONITOR_WORDS = (0xFFF819F4, 0xFFF819F6, 0xFFF819F8)       # 0: nothing wrong
FAULT_WORD, FAULT_BITS = 0xFFF81048, 0x600                 # the bits that make lkas_output put out 0
LKAS_ON, LKAS_FAULT = 6, 7                                 # values of LK_STATE
TOP_SPEED, FULL, CALLS_EACH, SETTLE = 600, 32767, 2, .5    # 300 km/h; seconds of lane keep before the first forced call


def line_stock(axis, vals, v):
  """The limit at raw speed v as the stock code computes it. Each segment's slope is (dy << 15) / dx, cut toward zero; the limit is the
  value at the lower knot plus or minus (dx * |slope|) >> 15. Below the first knot the first value holds, from the last knot the last."""
  if v < axis[0]:
    return vals[0]
  for i in range(len(axis) - 1):
    if v < axis[i + 1]:
      dy, dxs = vals[i + 1] - vals[i], axis[i + 1] - axis[i]
      mag = (abs(dy) << 15) // dxs
      step = ((v - axis[i]) * mag) >> 15
      return vals[i] + (step if dy >= 0 else -step)
  return vals[-1]


def table(img, where):
  return [list(struct.unpack_from(">9H", img, a)) for a in where]


def check(path):
  img = open(path, "rb").read()
  axis, limits = table(img, APP_TABLE)
  want = [line_stock(axis, limits, v) for v in range(TOP_SPEED + 1)]
  forced = [(v, sign) for sign in (1, -1) for v in range(TOP_SPEED + 1) for _ in range(CALLS_EACH)]
  b, _, end = B.start_replay(path, 90, (LKAS_OUTPUT, MONITOR))
  wrong, seen, left = collections.Counter(), set(), iter(forced)
  on_since = now = done = None                             # when lane keep came on, the forced (speed, sign), when the sweep ended

  def s16(a):
    v = b.cpu.read(a, 2)
    return v - 0x10000 if v >> 15 else v

  def quiet():
    return not any(b.cpu.read(a, 2) for a in MONITOR_WORDS)

  def on_stop(pc, t):
    nonlocal on_since, now, done
    state = b.cpu.read(LK_STATE, 1)
    if pc == MONITOR and now:
      (v, sign), was = now, sum(wrong.values())
      wrong["speed"] += s16(SPEED_USED) != v
      wrong["limit looked up"] += s16(LIMIT) != want[v]
      wrong["torque after the limit"] += s16(LIMITED) != sign * want[v]
      wrong["torque at the end"] += s16(FINAL) != sign * want[v]
      if sum(wrong.values()) > was and sum(wrong.values()) < 5:
        print("  wrong at", v / 2, "km/h, sign", sign, {n: s16(a) for n, a in (("limit", LIMIT), ("limited", LIMITED), ("final", FINAL))}, "want", want[v])
      seen.add(now)
    elif pc == LKAS_OUTPUT:
      # the monitor has run since the forced call before this one
      wrong["monitor raised"] += bool(now or done) and not (quiet() and not b.cpu.read(FAULT_WORD, 2) & FAULT_BITS)
      wrong["lane keep dropped out"] += bool(now) and state != LKAS_ON
      wrong["lane keep in fault afterwards"] += bool(done) and state == LKAS_FAULT
      now = None
      if wrong["lane keep dropped out"] or done and t > done + 1:
        return True
      if state != LKAS_ON:
        on_since = None
        return False
      on_since = on_since or t
      if t >= on_since + SETTLE and not done:
        now = next(left, None)
        done = done or now is None and t or None
        if now:
          b.cpu.write(SPEED, 2, now[0])
          b.cpu.write(REQUEST, 2, now[1] * FULL & 0xFFFF)
    return False
  B.run(b, end, on_stop)
  wrong = {k: n for k, n in wrong.items() if n}
  equal, all_seen = table(img, MONITOR_TABLE) == [axis, limits], len(seen) == 2 * len(want)
  ok = bool(equal and all_seen and done and not wrong)
  print(f"limits {limits} at {[a / 2 for a in axis]} km/h; the monitor's copy is {'the same' if equal else 'DIFFERENT'}")
  print(f"rom_fullscale: {len(seen)} of {2 * len(want)} speeds and signs, wrong {wrong}  {'PASS' if ok else 'FAIL'}")
  return ok


def main():
  args = [a for a in sys.argv[1:] if a != "--plant"]
  if len(args) != 1 or args[0].startswith("-"):
    sys.exit(__doc__.split("\n\n", 1)[1].strip())
  if "--plant" not in sys.argv:
    return int(not check(args[0]))
  img = bytearray(open(args[0], "rb").read())
  at = MONITOR_TABLE[1] + 2 * 5
  struct.pack_into(">H", img, at, struct.unpack_from(">H", img, at)[0] - 60)
  with tempfile.TemporaryDirectory() as tmp:
    path = os.path.join(tmp, "planted.bin")
    with open(path, "wb") as f:
      f.write(B.with_checksums(img))
    return int(not check(path))


if __name__ == "__main__":
  sys.exit(main())
