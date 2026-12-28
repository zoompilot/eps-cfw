#!/usr/bin/env python3
"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Makes and applies patches. A patch holds only the bytes this project writes, never stock bytes, so it can be shared; it is applied to your
own stock backup.

  mk_patch.py make  STOCK IMAGE OUT.json [--label TEXT]   diff a built image against the stock image
  mk_patch.py apply STOCK PATCH.json OUT.bin                rebuild the image from the stock image and the patch
  mk_patch.py check STOCK PATCH.json                        apply in memory and verify both hashes

Format "eps-cfw-patch/1" (JSON, one object):
  format          "eps-cfw-patch/1"
  label           free text (the builder's file stem, e.g. TEST-ONLY-NOT-FOR-CAR_...)
  size            image size in bytes (0x60000)
  stock_sha256    sha256 of the stock image the patch applies to; apply refuses any other input
  result_sha256   sha256 of the image after applying; apply refuses to write a different result
  changed_bytes   number of bytes that differ from stock
  runs            [{"addr": "0x4bb00", "data": "<hex>"}, ...] in address order, not overlapping
Each run starts and ends on a byte that differs from stock. Inside a run, a byte equal to stock is allowed only if the
stock byte is 0xFF (erased flash; writing 0xFF over 0xFF changes nothing); runs are split at any other unchanged
byte. So every byte in a patch is either written by this project or 0xFF.

Every command refuses a stock image other than KSD5-3210X-C-00. Apply also refuses a run that touches the boot block
0x0000-0x7FFF or lies outside the image.
"""
import argparse
import hashlib
import json

FORMAT = "eps-cfw-patch/1"
SIZE = 0x60000
BOOT_END = 0x8000
STOCK_SHA256 = "a7cb3861d8477bf17005695272feeb0a875b9ddba7be82d2e68b6358f7d6528c"


def sha(b):
  return hashlib.sha256(b).hexdigest()


def make_runs(stock, img):
  runs, i, n = [], 0, len(stock)
  while i < n:
    if img[i] == stock[i]:
      i += 1
      continue
    j = i + 1                  # extend while bytes differ, or are erased 0xFF in both and a later byte differs
    end = i + 1
    while j < n:
      if img[j] != stock[j]:
        end = j + 1
      elif not (stock[j] == 0xFF and img[j] == 0xFF):
        break
      j += 1
    runs.append((i, bytes(img[i:end])))
    i = end
  return runs


def make(stock, img, label):
  if len(stock) != SIZE or len(img) != SIZE:
    raise SystemExit(f"both images must be {SIZE:#x} bytes")
  runs = make_runs(stock, img)
  for a, d in runs:
    for k, b in enumerate(d):
      assert b != stock[a + k] or b == 0xFF, (hex(a + k), "stock byte in a run")
  return {"format": FORMAT, "label": label, "size": SIZE, "stock_sha256": sha(stock), "result_sha256": sha(img),
          "changed_bytes": sum(1 for x, y in zip(stock, img) if x != y),
          "runs": [{"addr": f"{a:#x}", "data": d.hex()} for a, d in runs]}


def apply(stock, patch):
  if patch.get("format") != FORMAT:
    raise SystemExit(f"not an {FORMAT} patch")
  if len(stock) != patch["size"] or sha(stock) != patch["stock_sha256"]:
    raise SystemExit(f"stock image sha256 {sha(stock)} is not the patch's {patch['stock_sha256']}")
  img, last = bytearray(stock), -1
  for r in patch["runs"]:
    a, d = int(r["addr"], 16), bytes.fromhex(r["data"])
    if a < BOOT_END:
      raise SystemExit(f"run at {a:#x} touches the boot block 0x0000-0x7FFF")
    if a <= last or a + len(d) > SIZE or not d:
      raise SystemExit(f"run at {a:#x} overlaps, is empty or leaves the image")
    img[a:a + len(d)] = d
    last = a + len(d) - 1
  if sha(img) != patch["result_sha256"]:
    raise SystemExit(f"result sha256 {sha(img)} is not the patch's {patch['result_sha256']}")
  return bytes(img)


def main():
  ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[1])
  sub = ap.add_subparsers(dest="cmd", required=True)
  m = sub.add_parser("make"); m.add_argument("stock"); m.add_argument("image"); m.add_argument("out")
  m.add_argument("--label", default="")
  a_ = sub.add_parser("apply"); a_.add_argument("stock"); a_.add_argument("patch"); a_.add_argument("out")
  c = sub.add_parser("check"); c.add_argument("stock"); c.add_argument("patch")
  x = ap.parse_args()
  stock = open(x.stock, "rb").read()
  if sha(stock) != STOCK_SHA256:
    raise SystemExit(f"{x.stock}: sha256 {sha(stock)} is not the stock image KSD5-3210X-C-00 this project is for")
  if x.cmd == "make":
    p = make(stock, open(x.image, "rb").read(), x.label)
    if apply(stock, p) != open(x.image, "rb").read():
      raise SystemExit("internal: patch does not reproduce the image")
    with open(x.out, "w") as f:
      json.dump(p, f, indent=1)
      f.write("\n")
    print(f"{x.out}: {len(p['runs'])} runs, {p['changed_bytes']} changed bytes, "
          f"{sum(len(r['data']) // 2 for r in p['runs'])} bytes carried, result {p['result_sha256']}")
  else:
    img = apply(stock, json.load(open(x.patch)))
    if x.cmd == "apply":
      open(x.out, "wb").write(img)
    print(f"ok: result sha256 {sha(img)}" + (f", wrote {x.out}" if x.cmd == "apply" else ""))


if __name__ == "__main__":
  main()
