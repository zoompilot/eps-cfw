#!/usr/bin/env python3
"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Checks that this repository holds no bytes of the stock EPS image.

  python3 tools/check_clean.py STOCK_IMAGE [--all] [--min N] [--selftest] [FILE...]

STOCK_IMAGE is your own backup of the stock application image (0x60000 bytes, boot block 0x0000-0x7FFF included,
sha256 a7cb3861...6528c). The image is only read. Files checked: every tracked file (git ls-files), or every file
under the repository with --all, or the FILE arguments.

A file fails if:
  1. any run of N (default 16) or more consecutive bytes equals a run in the stock image, ignoring runs that are all
     0x00 or all 0xFF. Runs are searched in these encodings of the file:
       raw    the file's bytes
       hex    maximal runs of hex tokens with an even digit count (optional 0x prefix, any non-hex separator that is
              not a letter or digit, e.g. "d322430b", "d3 22 43 0b", "0xd3, 0x22", "0xd322, 0x430b"), decoded
              big-endian, and also byte-swapped per token for 2- and 4-byte tokens (little-endian arrays)
       dec    maximal runs of decimal tokens 0..255 separated by commas/spaces (C or Python byte arrays)
       lst    listing columns: on consecutive lines that start with an address, the next 2- or 4-byte hex token
              (the opcode column of a disassembly listing), concatenated across lines
  2. it is binary (holds a NUL byte or is not UTF-8) and 64 KiB or larger.
A gzip file is checked by what it holds: it is decompressed and the rules above apply to the content (the compressed
bytes say nothing either way). A gzip file that does not decompress fails.
A PDF is checked the same way: each stream is unpacked and has to pass rule 1, and so does what is left outside the
streams, which also has to pass rule 2 (less the header's comment of four high bytes). A stream in another packing than
Flate, or one that does not unpack, fails. In an embedded TrueType font a run with one byte that isn't zero is padding
and passes: every font has such runs, and so does the stock image.
--selftest plants stock bytes in each of these forms in temporary files; every one has to be caught.
Exit 0 only if no file fails. Every hit is printed with the file, the encoding, the offset in the decoded stream and
the stock address it equals.
"""
import argparse
import gzip
import hashlib
import os
import re
import subprocess
import sys
import zlib

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
STOCK_SHA256 = "a7cb3861d8477bf17005695272feeb0a875b9ddba7be82d2e68b6358f7d6528c"
BIN_LIMIT = 64 * 1024

HEXTOK = re.compile(r"(?<![0-9A-Za-z_])(?:0[xX])?([0-9A-Fa-f]+)(?![0-9A-Za-z_])")
DECRUN = re.compile(r"(?<![0-9A-Za-z_.])(\d{1,3})(?:\s*,\s*|\s+)(?=\d)")
LSTLINE = re.compile(r"^\s*(?:0[xX])?([0-9A-Fa-f]{4,8})[:\s]+(?:0[xX])?([0-9A-Fa-f]{4}|[0-9A-Fa-f]{8})\b")


def stock_index(img, n):
  idx = {}
  for i in range(len(img) - n + 1):
    w = img[i:i + n]
    if w.count(0) == n or w.count(0xFF) == n:
      continue
    idx.setdefault(w, i)
  return idx


def hits_in(stream, idx, n):
  """Maximal matching runs: (offset in stream, stock address, length)."""
  out, i, L = [], 0, len(stream)
  while i + n <= L:
    a = idx.get(bytes(stream[i:i + n]))
    if a is None:
      i += 1
      continue
    k = n
    while i + k < L and a + k < IMG_LEN and stream[i + k] == IMG[a + k]:
      k += 1
    out.append((i, a, k))
    i += k
  return out


def hex_streams(text):
  """Yield (name, bytes) for each maximal run of adjacent even-length hex tokens."""
  runs, cur, last_end, widths = [], [], None, set()
  for m in HEXTOK.finditer(text):
    tok = m.group(1)
    sep = text[last_end:m.start()] if last_end is not None else ""
    contiguous = last_end is not None and not re.search(r"[0-9A-Za-z_]", sep) and len(sep) <= 8
    if len(tok) % 2 or not contiguous:
      if cur:
        runs.append((cur, widths))
      cur, widths = [], set()
    if len(tok) % 2 == 0:
      cur.append(tok)
      widths.add(len(tok))
    last_end = m.end()
  if cur:
    runs.append((cur, widths))
  for toks, w in runs:
    total = sum(len(t) for t in toks) // 2
    if total < MIN:
      continue
    yield "hex", bytes.fromhex("".join(toks))
    if w == {4} or w == {8}:
      yield "hex-le", b"".join(bytes.fromhex(t)[::-1] for t in toks)


def dec_streams(text):
  for m in re.finditer(r"(?<![0-9A-Za-z_.])\d{1,3}(?:\s*,\s*\d{1,3}){%d,}(?![0-9A-Za-z_.])" % (MIN - 1), text):
    vals = [int(x) for x in re.findall(r"\d+", m.group(0))]
    run = []
    for v in vals + [999]:
      if v <= 255:
        run.append(v)
      else:
        if len(run) >= MIN:
          yield "dec", bytes(run)
        run = []


def lst_streams(text):
  cur = bytearray()
  for line in text.splitlines():
    m = LSTLINE.match(line)
    if m:
      cur += bytes.fromhex(m.group(2))
    else:
      if len(cur) >= MIN:
        yield "lst", bytes(cur)
      cur = bytearray()
  if len(cur) >= MIN:
    yield "lst", bytes(cur)


def hit_class(b):
  """Informational label for a hit (it fails either way): 'low-diversity' (at most 3 distinct bytes or 16-bit words,
  e.g. a table of one repeated value), 'sh-prologue/epilogue' (only register push/pop, sts.l/lds.l pr, rts, add #imm,r15:
  the sequence any SH compiler emits), else 'content'."""
  words = [b[i] << 8 | b[i + 1] for i in range(0, len(b) - 1, 2)]
  if len(set(b)) <= 3 or len(set(words)) <= 3:
    return "low-diversity"
  if all((w & 0xFF0F) == 0x2F06 or (w & 0xF0FF) == 0x60F6 or w in (0x4F22, 0x4F26, 0x000B) or (w & 0xFF00) == 0x7F00
         for w in words):
    return "sh-prologue/epilogue"
  return "content"


def check_file(path, idx):
  data = open(path, "rb").read()
  if data[:2] == b"\x1f\x8b":
    try:
      inner = gzip.decompress(data)
    except (OSError, EOFError) as e:
      return [f"gzip file that does not decompress: {e}"]
    return [f"in the gzip content: {x}" for x in check_bytes(inner, idx)]
  if data[:5] == b"%PDF-":
    return check_pdf(data, idx)
  return check_bytes(data, idx)


PDFSTREAM = re.compile(rb"stream\r?\n")


def check_pdf(data, idx):
  problems, outside = [], []
  mark = re.match(rb"%PDF-\d\.\d\r?\n%[\x80-\xff]{4}\r?\n", data)
  end = mark.end() if mark else 0
  while m := PDFSTREAM.search(data, end):
    head = data[end:m.start()]
    outside.append(head)
    head = head[head.rfind(b" obj") + 1:]
    stop = data.find(b"endstream", m.end())
    if stop < 0:
      return problems + [f"PDF stream at {m.start():#x} has no end"]
    body, end = data[m.end():stop], stop + len(b"endstream")
    if b"/Filter" in head:
      if not re.search(rb"/Filter\s*(/FlateDecode|\[\s*/FlateDecode\s*\])", head) or b"/DecodeParms" in head:
        problems.append(f"PDF stream at {m.start():#x} is not plain Flate")
        continue
      d = zlib.decompressobj()
      try:
        inner = d.decompress(body)
      except zlib.error as e:
        problems.append(f"PDF stream at {m.start():#x} does not unpack: {e}")
        continue
      if not d.eof or d.unused_data.strip(b"\r\n"):
        problems.append(f"PDF stream at {m.start():#x} is cut short or has bytes after its end")
      body = inner
    font = b"/Length1" in head and body[:4] == b"\0\1\0\0"
    problems += [f"in the PDF stream at {m.start():#x}: {x}" for x in check_bytes(body, idx, limit=False, padding=font)]
  outside.append(data[end:])
  return problems + [f"in the PDF outside its streams: {x}" for x in check_bytes(b"".join(outside), idx)]


def check_bytes(data, idx, limit=True, padding=False):
  problems = []
  try:
    text = data.decode("utf-8")
    binary = "\0" in text
  except UnicodeDecodeError:
    text, binary = None, True
  if limit and binary and len(data) >= BIN_LIMIT:
    problems.append(f"binary file of {len(data)} bytes (limit {BIN_LIMIT})")
  streams = [("raw", data)]
  if text is not None:
    streams += list(hex_streams(text)) + list(dec_streams(text)) + list(lst_streams(text))
  for name, s in streams:
    for off, a, k in hits_in(s, idx, MIN):
      if padding and k - s[off:off + k].count(0) == 1:
        continue
      problems.append(f"{name}: {k} bytes at stream offset {off:#x} equal stock {a:#07x}..{a + k - 1:#07x} "
                      f"[{hit_class(s[off:off + k])}]: {s[off:off + min(k, 24)].hex()}{'...' if k > 24 else ''}")
  return problems


def selftest(idx):
  """Positive controls: stock bytes in each encoding must be caught; a clean file must pass. Uses no fixed stock
  bytes: it takes them from the image you pass (a code area and a boot-block area)."""
  import tempfile

  def pdf(filt, body):
    return b"%PDF-1.4\n1 0 obj\n<</Length " + str(len(body)).encode() + filt + b">> stream\n" + body + b"\nendstream\nendobj\n"

  b, boot = IMG[0x49040:0x49054], IMG[0x3BF0:0x3C04]
  cases = {
    "raw.bin": b"xx" + b + b"yy",
    "hex.txt": ("x = '" + b.hex() + "'\n").encode(),
    "hexsp.txt": (" ".join(f"{c:02X}" for c in boot) + "\n").encode(),
    "carr.c": ("const unsigned char a[] = {\n  " + ",\n  ".join(f"0x{c:02x}" for c in b) + "\n};\n").encode(),
    "words.c": ("u16 w[] = {" + ", ".join(f"0x{b[i]:02x}{b[i + 1]:02x}" for i in range(0, 20, 2)) + "};\n").encode(),
    "le.c": ("u16 w[] = {" + ", ".join(f"0x{b[i + 1]:02x}{b[i]:02x}" for i in range(0, 20, 2)) + "};\n").encode(),
    "dec.py": ("x = bytes([" + ", ".join(str(c) for c in boot) + "])\n").encode(),
    "lst.txt": "".join(f"{0x49040 + i:08X}  {b[i]:02X}{b[i + 1]:02X}   insn\n" for i in range(0, 20, 2)).encode(),
    "big.bin": bytes(range(256)) * 256 + b"\0",
    "hex.json.gz": gzip.compress(("{\"x\": \"" + b.hex() + "\"}\n").encode()),
    "bigbin.gz": gzip.compress(bytes(range(256)) * 256 + b"\0"),
    "flate.pdf": pdf(b"/Filter /FlateDecode", zlib.compress(b"xx" + b + b"yy")),
    "flatehex.pdf": pdf(b"/Filter /FlateDecode", zlib.compress(b.hex().encode())),
    "plain.pdf": pdf(b"", b"xx" + b + b"yy"),
    "outside.pdf": pdf(b"", b"text") + b"%" + b,
    "otherfilter.pdf": pdf(b"/Filter /DCTDecode", b"text"),
    "font.pdf": pdf(b"/Filter /FlateDecode /Length1 99", zlib.compress(b"\0\1\0\0" + b)),
    "after.pdf": pdf(b"/Filter /FlateDecode", zlib.compress(b"text") + b"more"),
  }
  bad = 0
  clean = {"clean.txt (15-byte runs)": (b[:15].hex() + "\n" + boot[:15].hex() + "\n").encode(),
           "clean.pdf (15-byte run)": pdf(b"/Filter /FlateDecode", zlib.compress(b[:15]))}
  with tempfile.TemporaryDirectory() as td:
    for name, data in cases.items():
      p = os.path.join(td, name)
      open(p, "wb").write(data)
      caught = bool(check_file(p, idx))
      print(f"selftest {name}: {'caught' if caught else 'MISSED'}")
      bad += not caught
    for name, data in clean.items():
      p = os.path.join(td, "clean")
      open(p, "wb").write(data)
      ok = not check_file(p, idx)
      print(f"selftest {name}: {'passes' if ok else 'FLAGGED'}")
      bad += not ok
  return bad


def tracked_files(all_files):
  if not all_files:
    try:
      r = subprocess.run(["git", "-C", ROOT, "ls-files", "-z"], capture_output=True, check=True)
      return [os.path.join(ROOT, p) for p in r.stdout.decode().split("\0") if p]
    except (subprocess.CalledProcessError, FileNotFoundError):
      pass
  out = []
  for d, dirs, files in os.walk(ROOT):
    dirs[:] = [x for x in dirs if x not in (".git", "__pycache__", "out")]
    out += [os.path.join(d, f) for f in files]
  return sorted(out)


def main():
  global IMG, IMG_LEN, MIN
  ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[1], formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument("stock", help="your own stock image backup (read only)")
  ap.add_argument("files", nargs="*")
  ap.add_argument("--all", action="store_true", help="every file under the repository, tracked or not")
  ap.add_argument("--min", type=int, default=16)
  ap.add_argument("--selftest", action="store_true", help="run the positive controls and exit")
  a = ap.parse_args()
  MIN = a.min
  IMG = open(a.stock, "rb").read()
  IMG_LEN = len(IMG)
  h = hashlib.sha256(IMG).hexdigest()
  if h != STOCK_SHA256:
    print(f"warning: stock image sha256 {h} is not {STOCK_SHA256}", file=sys.stderr)
  idx = stock_index(IMG, MIN)
  if a.selftest:
    return 1 if selftest(idx) else 0
  files = [os.path.abspath(f) for f in a.files] or tracked_files(a.all)
  bad = 0
  for f in files:
    if not os.path.isfile(f) or os.path.islink(f):
      continue
    p = check_file(f, idx)
    if p:
      bad += 1
      rel = os.path.relpath(f, ROOT)
      for x in p:
        print(f"FAIL {rel}: {x}")
  print(f"check_clean: {len(files)} files, {bad} failing, min run {MIN} bytes, stock {h[:16]}")
  return 1 if bad else 0


IMG, IMG_LEN, MIN = b"", 0, 16
if __name__ == "__main__":
  sys.exit(main())
