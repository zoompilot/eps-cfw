#!/usr/bin/env python3
"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

V6 package E3: V5.3's negative controls (build_image_cases.py, V5.3's own file, unchanged) on a three-region V6 build.

The V5.3 test bodies run as they are, with the cave build, the spec, the calibration and --v6 swapped underneath, so each
plant must be refused by the check id V5.3 names: 4.7, 4.9, 4.10a, 4.10b, 4.16 (region 1 and region 2; V6's region 2
stores 0x16), 4.20, 4.34 and the car gate. Region3 adds the same kinds of plant in region 3 where the check covers it.
Not covered by a region-3 form, because the check does not read region 3: 4.7 (region 3's end is 4.41 / 4.44), 4.16 (it
reads _frame_slow and _frame_slow_v53 only) and 4.34 (region 1's pin); 4.20 is one record for the whole build. The seed
entry (4.10b) runs in region 1 only; a region-1 call literal bent into region 3 is refused at 4.43 before the walk.

  WP7_V6_CAVE_DIR=<V6 cave build> WP7_V6_SPEC=<its spec> python3 -I test_build_image.py [-v]
WP7_V6_RELEASE names the raised image (consts.V6_CALS; default R-S1, which stands in for the final one).
"""
import contextlib
import inspect
import json
import os
import re
import shutil
import struct
import sys
import tempfile
import unittest
from unittest import mock

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import build_image_cases as T  # noqa: E402
os.environ["V6_IMAGE_REGISTER"] = os.path.join(tempfile.mkdtemp(), "register.jsonl")      # the tests' own: the real one refuses their images
open(os.environ["V6_IMAGE_REGISTER"], "w").close()
import release_gate as V6G  # noqa: E402
import limit_tables as V6R  # noqa: E402

B = T.B
V6_CAVE = os.environ.get("WP7_V6_CAVE_DIR", "")
V6_SPEC = os.path.abspath(os.environ.get("WP7_V6_SPEC") or os.path.join(B.EA, "spec"))
RELEASE = os.environ.get("WP7_V6_RELEASE", "R-S1")
needs_v6 = unittest.skipUnless(V6_CAVE and os.path.isfile(os.path.join(V6_CAVE, "cave3.bin")),
                               "set WP7_V6_CAVE_DIR to a V6 cave build (firmware/build.sh with V6=1)")
_cave_decode = T.cave_decode


def mods6():
  b = B.Build(B.parse_args(["--v6", "--checklist", "--spec", V6_SPEC]), log=T.quiet)
  b.load_spec()
  assert b.C.REV6 and b.C.BUILD_ID == 0x16
  return b.C, b.CS, b.A


@needs_v6
class V6Base(T.Base):
  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    p = mock.patch.multiple(T, CAVE=V6_CAVE, SPEC=V6_SPEC, CAL=RELEASE, CONF=RELEASE, R28=True, R33=True, mods=mods6, R2_AT=B.CR.R2_ORG,
                            cave_decode=lambda cave=V6_CAVE: _cave_decode(cave))
    p.start()
    cls.addClassCleanup(p.stop)
    cls.addClassCleanup(cls.v6_off)

  @staticmethod
  def v6_off():
    m = sys.modules.get("consts")
    if m is not None and hasattr(m, "set_rev6"):
      m.set_rev6(False)

  def argv(self, *extra, stock=None, cave=None, cal=None, mode="--test", spec=None):
    return ["--v6"] + super().argv(*extra, stock=stock, cave=cave or V6_CAVE, cal=cal or RELEASE, mode=mode, spec=spec or V6_SPEC)

  def two_region_variant(self, d, patches):
    """V5.3's helper, then what V6's regions.json says of region 1 beside its sha256: the code before the tail."""
    super().two_region_variant(d, patches)
    p = os.path.join(d, "regions.json")
    rj, n = json.load(open(p)), B.CR.R1_CODE_LEN
    blob = open(os.path.join(d, "cave.bin"), "rb").read()
    rj["regions"][0].update(code_length=n, code_sha256=B.sha(blob[:n]))
    json.dump(rj, open(p, "w"), indent=1)

  def region_variant(self, n, patches, base=None):
    """A copy of the cave build with region n's (2 or 3) bytes patched the same way in caveN.bin, caveN.elf and cave.elf,
    regions.json and cave.sha256 rewritten. base: a variant directory to patch on top of (default: a clean copy)."""
    d = base or self.cave_variant([])
    p = os.path.join(d, f"cave{n}.bin")
    rj = json.load(open(os.path.join(d, "regions.json")))
    row = next(r for r in rj["regions"] if r["name"] == f"r{n}")
    blob = bytearray(open(p, "rb").read())
    for addr, nb in patches:
      self.assertTrue(row["org"] <= addr and addr + len(nb) <= row["org"] + len(blob), hex(addr))
      blob[addr - row["org"]:addr - row["org"] + len(nb)] = nb
    open(p, "wb").write(blob)
    for f in (f"cave{n}.elf", "cave.elf"):
      e = bytearray(open(os.path.join(d, f), "rb").read())
      done = 0
      for sa, sz, off, typ, flags in (x[:5] for x in B.S.read_elf(bytes(e))["sections"].values()):
        for addr, nb in patches:
          if flags & 2 and sa <= addr and addr + len(nb) <= sa + sz:
            e[off + addr - sa:off + addr - sa + len(nb)] = nb
            done += 1
      self.assertEqual(done, len(patches), f)
      open(os.path.join(d, f), "wb").write(e)
    row["sha256"] = B.sha(bytes(blob))
    json.dump(rj, open(os.path.join(d, "regions.json"), "w"), indent=1)
    sp = os.path.join(d, "cave.sha256")
    names = [ln.split()[1] for ln in open(sp) if len(ln.split()) == 2]
    open(sp, "w").write("".join(f"{B.sha(open(os.path.join(d, x), 'rb').read())}  {x}\n" for x in names))
    return d

  def region3_decode(self):
    """(consts, blob, origin, symbols, decode) of region 3 alone, from cave3.bin / cave3.elf."""
    C = mods6()[0]
    b3 = open(os.path.join(V6_CAVE, "cave3.bin"), "rb").read()
    elf = B.S.read_elf(open(os.path.join(V6_CAVE, "cave3.elf"), "rb").read())
    # by its place: cave3.elf's first code section is region 1's tail
    org, sz = next(x[:2] for x in elf["sections"].values() if x[4] & 4 and x[1] and x[0] == C.R3_ORG)
    self.assertEqual(org, C.R3_ORG)
    fs = sorted(v for v in elf["symbols"].values() if org <= v < org + sz)
    return C, b3, org, elf["symbols"], B.S.decode_cave(b3, org, org + sz, fs, fixed={13: C.STATE_BASE})


class Port33(V6Base):
  """V5.3's negatives, bodies unchanged. The ids in the comments are the ones the bodies assert."""
  region2_variant = T.Negative.region2_variant
  region2_decode = T.Negative.region2_decode
  for _n in ("test_04_cave_overlaps_calibration",                    # 4.7
             "test_14_calibration_at_the_old_address",               # 4.7, 4.21
             "test_05c_forbidden_instruction",                       # 4.9, region 1
             "test_33c_region2_forbidden_instruction",               # 4.9, region 2
             "test_05_forbidden_address_in_cave",                    # 4.10a, region 1
             "test_05b_trampoline_jumps_elsewhere",                  # 4.10a
             "test_18c_main_cave_writes_seed_block",                 # 4.10a
             "test_33d_region2_forbidden_address",                   # 4.10a, region 2
             "test_18_seed_calls_wrong_stock_function",              # 4.10b
             "test_18b_seed_routine_writes_main_block",              # 4.10b
             "test_18d_seed_write_through_unknown_pointer",          # 4.10b
             "test_06_build_id_differs",                             # 4.16, region 1 (0x14)
             "test_33b_region2_build_id_differs",                    # 4.16, region 2 (0x16)
             "test_15b_cave_without_spec_record",                    # 4.20
             "test_15d_spec_copy_with_other_consts",                 # 4.20
             "test_33_tampered_region1_is_refused_by_its_pin",       # 4.34
             "test_08b_for_car_gate_without_stamp_or_owner_file"):   # car gate
    locals()[_n] = T.Negative.__dict__[_n]
  del _n

  def test_08c_for_car_gate_wrong_stamp(self):
    """V5.3's body starts from complete files that pass, and tries seven changed ones. A raised image does not pass while the spec holds it back (V6R.car_hold_refusal,
    test_v6_car_hold.py), and with the hold in place every changed file would "pass" the test whatever the stamp said. So: complete files are refused by the hold and by
    nothing else, or pass where the spec has lifted it; V5.3's body runs with the hold answered, each refusal for its own reason; and test_v6_08d goes through EVERY field."""
    body, gate, whys = T.Negative.__dict__["test_08c_for_car_gate_wrong_stamp"], B.Build.car_gate, []

    def watched(b, sha):
      whys.append(self.asked(gate, b, sha))
      with mock.patch.multiple(B.V6R, car_hold_refusal=lambda *a: None, over_fade_refusal=lambda *a: None):
        try:
          return gate(b, sha)
        except B.BuildError as e:
          whys.append(str(e))
          raise
    with mock.patch.object(B.Build, "car_gate", watched), mock.patch.object(B.V6G, "problems", return_value=[]):          # V6's sections: test_v6_08e
      body(self)
    self.hold_alone(whys.pop(0))
    own = whys[1::2]
    for w, k in zip(own, ("cave_bin_sha256", "image_sha256", "cal_id", "confirmed_cals_sha256", "proof stamp format", B.REQUIRED_PROOFS[-1], "owner decision decision")):
      self.assertIn(k, w)
      self.assertNotIn("not for a car", w)
    self.assertEqual((len(whys), len(own)), (14, 7))

  @staticmethod
  def asked(gate, b, sha):
    """the gate as it is: its refusal, or None"""
    try:
      gate(b, sha)
    except B.BuildError as e:
      return str(e)

  def hold_alone(self, why):
    """complete files: refused by the hold on raised images and by nothing else, or, where the spec says that this image is for a car, not refused at all"""
    C = mods6()[0]
    ask = getattr(C, "v6_for_car", None)
    if ask is not None and ask(RELEASE) is True:
      self.assertIsNone(why)
    else:
      self.assertIn("not for a car", why or "")
      self.assertFalse("proof" in why or "owner decision" in why, why)

  def test_v6_08d_every_field_of_stamp_proofs_and_owner_decision(self):
    """A gap found on 2026-12-22: the car gate's body changes seven things; a gate that no longer compared the others, an owner's approval of ANOTHER image among them, still passed.
    Here every field the gate reads is changed alone, and left out alone, and the refusal has to name it. The list of fields is taken from the gate's own source, so a field that
    comes in later is not forgotten."""
    b = B.run(self.argv(), log=T.quiet)
    st, ow = os.path.join(self.out, "stamp.json"), os.path.join(self.out, "owner.json")
    stamp = {"format": B.STAMP_FORMAT, "cave_bin_sha256": b.cave_sha, "cave_elf_sha256": b.elf_sha, "build_id": b.C.BUILD_ID, "cal_version": b.C.CAL_VERSION, "layout_version": b.C.LAYOUT_VERSION,
             "consts_sha256": b.spec_files["consts.py"], "confirmed_cals_sha256": b.spec_files["confirmed_cals.py"], "spec_dir": b.spec_label, "cal_name": RELEASE, "cal_id": b.cal_id,
             "cal_block_sha256": B.sha(b.cal_blob), "image_sha256": b.image_sha, "proofs": [{"id": p, "result": "pass"} for p in B.REQUIRED_PROOFS]}
    owner = {"format": B.OWNER_FORMAT, "image_sha256": b.image_sha, "cal_name": RELEASE, "cal_id": b.cal_id, "decision": "approved", "owner": "test", "date": "2026-12-06"}
    b.a.proof_stamp, b.a.owner_decision = st, ow
    other = lambda v: v + 1 if isinstance(v, int) else ("0" * 64 if v != "0" * 64 else "1" * 64) if len(v) == 64 else v + "x"   # noqa: E731

    def why(s, o):
      json.dump(s, open(st, "w"))
      json.dump(o, open(ow, "w"))
      return self.asked(B.Build.car_gate, b, b.image_sha)
    seen = 0
    with mock.patch.multiple(B.V6R, car_hold_refusal=lambda *a: None, over_fade_refusal=lambda *a: None), mock.patch.object(B.V6G, "problems", return_value=[]):
      self.assertIsNone(why(stamp, owner))
      for k, v in stamp.items():
        for w in ([other(v)] if k != "proofs" else []) + [None]:
          with self.subTest(stamp=k, value=w):
            q = why({a: x for a, x in dict(stamp, **{k: w}).items() if x is not None}, owner) or ""
            self.assertIn(f"proof stamp {k} = " if k != "proofs" else f"proof {B.REQUIRED_PROOFS[0]} not 'pass'", q)
            self.assertNotIn("owner decision", q)
            seen += 1
      for p in B.REQUIRED_PROOFS:
        for r in ("fail", "PASS", None):
          with self.subTest(proof=p, result=r):
            q = why(dict(stamp, proofs=[x if x["id"] != p else dict(x, result=r) for x in stamp["proofs"] if r is not None or x["id"] != p]), owner) or ""
            self.assertEqual([x for x in B.REQUIRED_PROOFS if f"proof {x} not 'pass'" in q], [p])
            seen += 1
      for k, v in owner.items():
        for w in ([other(v)] if k not in ("owner", "date") else []) + ["", None]:
          with self.subTest(owner=k, value=w):
            q = why(stamp, {a: x for a, x in dict(owner, **{k: w}).items() if x is not None}) or ""
            self.assertIn(f"owner decision {k} = " if k not in ("owner", "date") else "lacks owner/date", q)
            self.assertNotIn("proof", q)
            seen += 1
      for path in (st, ow):          # not there, or no JSON
        for t in (None, "{", "[]"):
          with self.subTest(file=os.path.basename(path), text=t):
            json.dump(stamp, open(st, "w"))
            json.dump(owner, open(ow, "w"))
            open(path, "w").write(t) if t else os.remove(path)
            try:
              q = self.asked(B.Build.car_gate, b, b.image_sha)
            except Exception as e:          # noqa: BLE001   another error stops the build as well, but it is no refusal by the gate
              q = None if t != "[]" else f"stopped by {type(e).__name__}"
            self.assertTrue(q)
    # ---- test_v6_08e: V6's own sections, through the gate itself (release_gate.py; each row and fault is in test_v6_gate.py)
    imgs = {V6G.RELEASE: b.image_sha, **{f: str(i) * 64 for i, f in enumerate(V6G.FIXTURES)}}
    log = os.path.join(self.out, "logs")
    os.makedirs(log)
    rows = {}
    for i, cs in V6G.SECTIONS.items():
      for c in cs:
        p = os.path.join(log, "evaluate.log" if i in V6G.SUITE else f"{i}_{c}.log")
        with open(p, "a") as f:
          f.write(V6G.closing(f"{i}/{c}", imgs[V6G.RELEASE if c == "all" else c], 3) + "\n")
        rows[f"{i}/{c}"] = dict(result=V6G.STANDING.get(i, "pass"), image_sha256=imgs[V6G.RELEASE if c == "all" else c], log=os.path.relpath(p, self.out))
    words = os.path.join(self.out, "words.json")
    with open(words, "w") as f:
      json.dump({i: dict(decision="accepted", owner_words="test", date="2026-12-06", image_sha256=b.image_sha) for i in V6G.STANDING}, f)
    for r in rows.values():
      r["log_sha256"] = V6G.sha(os.path.join(self.out, r["log"]))
    full = dict(stamp, v6_sections=rows, v6_images=imgs)
    with mock.patch.object(B.V6G, "CHECKS", dict.fromkeys(rows, 3)), mock.patch.object(B.V6G, "DECISIONS", words):          # called as the builder calls it
      self.hold_alone(why(full, owner))
      with mock.patch.multiple(B.V6R, car_hold_refusal=lambda *a: None, over_fade_refusal=lambda *a: None):
        self.assertIsNone(why(full, owner))
        self.assertIn("names no sections", why(stamp, owner))          # V5.3's stamp, complete for 8.1 to 8.8: the gap this closes
        for k in rows:
          q = why(dict(full, v6_sections={a: x for a, x in rows.items() if a != k}), owner) or ""
          self.assertIn(f"section {k}: missing", q)
        with mock.patch.object(B.V6G, "DECISIONS", words + ".gone"):
          self.assertEqual((why(full, owner) or "").count("the owner's words"), len(V6G.STANDING))
    src = inspect.getsource(B.Build.car_gate)
    want, dec = src.split("want = {", 1)[1].split("}", 1)[0], src.split("for k, v in {", 1)[1].split("}.items()", 1)[0]
    self.assertEqual(set(re.findall(r'"(\w+)":', want)), set(stamp) - {"proofs"})
    self.assertEqual(set(re.findall(r'"(\w+)":', dec)), set(owner) - {"owner", "date"})
    self.assertEqual(seen, 2 * len(stamp) - 1 + 3 * len(B.REQUIRED_PROOFS) + 3 * 5 + 2 * 2)


class V6Only(V6Base):
  def test_v6_33b_region2_still_v53(self):
    """4.16: region 2 stores V5.3's id 0x15 (a stale region 2) where V6 wants 0x16."""
    C, b2, syms, fs, r = T.Negative.region2_decode(self)
    lo = syms["_frame_slow_v53"]
    hi = min(v for v in fs if v > lo)
    ea = C.STATE_BASE + C.STATE_FIELDS["tx_slow"][0] + 4
    hits = []
    for a in (a for a in r["insns"] if lo <= a < hi and b2[a - C.R2_ORG] >> 4 == 0xE and b2[a + 1 - C.R2_ORG] == C.BUILD_ID):
      m = bytearray(b2)
      m[a + 1 - C.R2_ORG] = C.BUILD_ID_53
      q = B.S.decode_cave(bytes(m), C.R2_ORG, T.r2_text_end(), fs, fixed={13: C.STATE_BASE})
      if B.S.const_byte_stores(bytes(m), C.R2_ORG, q, lo, hi, ea) == [C.BUILD_ID_53]:
        hits.append(a)
    self.assertEqual(len(hits), 1)
    d = self.region_variant(2, [(hits[0] + 1, bytes([C.BUILD_ID_53]))])
    self.refuse("4.16", self.argv(cave=d), f"region 2 [{C.BUILD_ID_53}] (want {C.BUILD_ID:#04x})")

  def test_v6_r3_forbidden_instruction(self):
    """4.9 in region 3: ldc r0,sr over a nop."""
    C, b3, org, syms, r = self.region3_decode()
    a = next(a for a in sorted(r["insns"]) if b3[a - org:a - org + 2] == b"\x00\x09")
    self.refuse("4.9", self.argv(cave=self.region_variant(3, [(a, bytes.fromhex("400e"))])), hex(a))

  def test_v6_r3_reads_a_forbidden_address(self):
    """4.10a in region 3: a load off r13 (STATE_BASE) moved to a seed-block word the main entry's snapshot does not list
    (it may read the seed magic at SEED_BASE itself)."""
    self.r13_access("R")

  def test_v6_r3_writes_the_seed_block(self):
    """4.10a in region 3: a store off r13 moved into the seed block."""
    self.r13_access("W")

  def r13_access(self, kind):
    # 32-bit form 3nm1 / <op>ddd: the displacement field is the low 12 bits, scaled by the size. mov.l @(disp12,r13)
    C, b3, org, syms, r = self.region3_decode()
    state = range(C.STATE_BASE, C.STATE_BASE + C.STATE_SIZE)
    hit = [a for a, k, ea, sz in r["access"] if k == kind and sz == 4 and ea in state and r["insns"][a][2] == 4
           and r["insns"][a][0] >> 12 == 3 and r["insns"][a][1] & 0xFFF == (ea - C.STATE_BASE) // 4
           and (r["insns"][a][0] >> (4 if kind == "R" else 8)) & 0xF == 13]
    self.assertTrue(hit, f"region 3 has no {kind} mov.l @(disp12,r13)")
    a = min(hit)
    snap = {x for x, _ in mods6()[2].SNAPSHOT}
    tgt = next(x for x in range(C.SEED_BASE, C.SEED_BASE + C.SEED_SIZE, 4) if kind == "W" or not snap & set(range(x, x + 4)))
    h2 = r["insns"][a][1] & 0xF000 | (tgt - C.STATE_BASE) // 4
    d = self.region_variant(3, [(a + 2, struct.pack(">H", h2))])
    self.refuse("4.10a", self.argv(cave=d), hex(tgt))

  def test_v6_r3_calls_into_a_function(self):
    """4.10a in region 3: a call / jump literal naming a region-1 function moved 4 bytes into it."""
    C, b3, org, syms, r = self.region3_decode()
    fs1 = set(_cave_decode(V6_CAVE)[2])
    lits = sorted({v for a, k, v in r["consts"] if k == "literal" and v in fs1})
    self.assertTrue(lits, "region 3 calls no region-1 function through a literal")
    o = B.S.find_all(b3, struct.pack(">I", lits[0]))
    d = self.region_variant(3, [(org + x, struct.pack(">I", lits[0] + 4)) for x in o])
    self.refuse("4.10a", self.argv(cave=d), f"at {lits[0] + 4:#x}: not an analysed function start")

  def test_v6_seed_literal_into_region3(self):
    """The seed trampoline's _seed_tick literal bent to a region-3 function: an undeclared region-3 word, 4.43."""
    C, b3, org, syms, r = self.region3_decode()
    blob, elf, fs, r1 = _cave_decode(V6_CAVE)
    at = [0x4BB00 + o for o in B.S.find_all(blob, struct.pack(">I", elf["symbols"]["_seed_tick"]))]
    self.assertEqual(len(at), 1)
    d = self.cave_variant([(at[0], struct.pack(">I", org))])
    self.refuse("4.43", self.argv(cave=d))

  @T.needs_full
  def test_v6_for_car_release_image_is_not_confirmed(self):
    """The whole car path with the release calibration taken out of confirmed_cals.CONFIRMED: 5.9 refuses before the gate."""
    mods6()
    import confirmed_cals as CC
    with mock.patch.dict(CC.CONFIRMED):
      del CC.CONFIRMED[RELEASE]
      self.refuse("5.9", self.argv(mode="--for-car"), "not a confirmed calibration")

  @T.needs_full
  def test_v6_for_car_confirmed_release_without_stamp(self):
    """V5.3's test_08a: the calibration confirmed (pinned here from consts itself), no stamp, no owner file: the car gate."""
    C = mods6()[0]
    cal = C.v6_cal(RELEASE)[0]
    import confirmed_cals as CC
    with mock.patch.dict(CC.CONFIRMED, {RELEASE: {k: cal[k] for k in C.CAL_DEFAULT}}):
      msg = self.refuse("car", self.argv(mode="--for-car"))
      self.assertIn("proof stamp missing", msg)
      self.assertIn("owner decision file missing", msg)
      moved = dict(CC.CONFIRMED[RELEASE], d_max=cal["d_max"] - 1)
      with mock.patch.dict(CC.CONFIRMED, {RELEASE: moved}):
        self.refuse("5.9", self.argv(mode="--for-car"), "d_max")

  @T.needs_full
  def test_v6_for_car_field_moved_by_one_count(self):
    """V5.3's test_08a2, second half: one count more in a field of the release calibration is refused at 5.2, by name."""
    C = mods6()[0]
    row = C.V6_CALS[RELEASE]
    for field in ("ki_q16", "ks_q16", "kf_d"):
      v = list(C.v6_cal(RELEASE)[0][field])
      moved = dict(row, main=dict(row["main"], **{field: v[:-1] + [v[-1] + 1]}))
      with self.subTest(field), mock.patch.dict(C.V6_CALS, {RELEASE: moved}):
        self.refuse("5.2", self.argv(mode="--for-car"), field)

  def test_v6_build_and_determinism(self):
    """V5.3's test_build_and_determinism on the release image: two builds from two working directories give the same files,
    no check fails. macOS side files (._*, exFAT) are not outputs of the builder."""
    files = lambda d: {f: open(os.path.join(d, f), "rb").read() for f in os.listdir(d) if not f.startswith("._")}   # noqa: E731
    b1 = B.run(self.argv(), log=T.quiet)
    first, other = files(self.build_out), os.path.join(self.out, "second")
    a2, cwd = self.argv(), os.getcwd()
    a2[a2.index("--out") + 1] = other
    try:
      os.chdir("/")
      b2 = B.run(a2, log=T.quiet)
    finally:
      os.chdir(cwd)
    self.assertEqual(first, files(other))
    self.assertEqual(b1.image_sha, b2.image_sha)
    self.assertTrue(first and all(f.startswith("TEST-ONLY-NOT-FOR-CAR_") for f in first))
    self.assertEqual([c for c in b1.checks if c[2] == "FAIL"], [])
    self.assertEqual(json.loads(first[b1.stem + ".diff.json"])["unattributed"], [])

  # ---- steps 5-7 on the release image ------------------------------------------------------------------------------------
  def after6(self, plant, only=None):
    """argv-level build whose image is changed after step 6. only: every other check records its FAIL and goes on."""
    real6, real_fail = B.Build.step6_write, B.Build.fail

    def step6(b):
      real6(b)
      plant(b)
      B.seal(b.img, B.SEAL_ORDER)

    def fail(b, cid, name, detail):
      if cid == only:
        real_fail(b, cid, name, detail)
      b.checks.append((cid, name, "FAIL", detail))
    c = contextlib.ExitStack()
    c.enter_context(mock.patch.object(B.Build, "step6_write", step6))
    if only:
      c.enter_context(mock.patch.object(B.Build, "fail", fail))
    return c

  def test_v6_clamp_floor_word_changed_in_the_image(self):
    """7.20h (V6-B5 (h), D10): one clamp_row word, then cap_a, zeroed in the finished image, consts unchanged. The plain
    build stops at the read-back (7.8); with every other check only recording, 7.20h refuses by itself."""
    C = mods6()[0]
    for field, k, where in (("clamp_row", 333, "raw speed 333 "), ("cap_a", 0, "raw speed 0..600 ")):
      off, kind, _ = C.CAL_OFFSETS[field]
      n = {"u16": 2, "s32": 4}[kind]
      at = C.CAL_ADDR + off + k * n

      def plant(b, at=at, n=n):
        b.img[at:at + n] = bytes(n)
        self.assertTrue(b.C.clamp_floor_ok(b.cal))
      for cid, only in (("7.8", None), ("7.20h", "7.20h")):
        with self.subTest(field=field, cid=cid), self.after6(plant, only):
          shutil.rmtree(self.build_out, ignore_errors=True)
          self.refuse(cid, self.argv(), where if only else None)

  def test_v6_table_moves_without_the_pin(self):
    """7.10 / 7.17: consts.ROM_R_VALS with one knot back at stock's word (raw 200: 862) while limit_tables's list stands; then with
    the list following it but not ROM_R; then with both: past 7.10 and both 7.17 rows, up to check_b4 (stubbed)."""
    C = mods6()[0]
    t = tuple(C.ROM_R_VALS[:6]) + (C.STOCK_LIM_VALS[6],) + tuple(C.ROM_R_VALS[7:])
    with mock.patch.object(C, "ROM_R_VALS", t):
      self.refuse("7.10", self.argv(), "pinned but left stock")
      rows = tuple((a, n, "") for a, n in V6R.pin_rows(self.stock, C.ROM_R_AXIS, t))
      with mock.patch.dict(V6R.STOCK_CHANGED_BY_VARIANT, {"R": rows}):
        self.refuse("7.17", self.argv(), "the builder's pin ROM_R")
        with mock.patch.object(V6R, "ROM_R", t), mock.patch.object(V6R, "check_b4", lambda *a: [("7.20", "x", "FAIL", "reached")]):
          self.refuse("7.20", self.argv(), "reached")

  def test_v6_rom_line_check_says_it_is_not_independent(self):
    C = mods6()[0]
    st = self.stock
    img = bytearray(st)
    img[V6R.APP_AXIS:V6R.APP_END] = img[V6R.MON_AXIS:V6R.MON_END] = V6R.table_bytes(tuple(C.ROM_R_AXIS), tuple(C.ROM_R_VALS))
    main, _, c6 = C.v6_blobs(RELEASE)
    rows = V6R.check_b4(st, bytes(img), "R", RELEASE, c6, C.v6_cal(RELEASE)[0]["d_max"], C)
    name = next(r[1] for r in rows if r[0] == "7.20d")
    for txt in ("NOT an independent check", "verify/rom_fullscale.py", "test_rom_line_fw_is_the_firmware_arithmetic"):
      self.assertIn(txt, name)
    root = os.path.dirname(HERE)
    self.assertTrue(os.path.isfile(os.path.join(root, "verify", "rom_fullscale.py")))
    self.assertIn("def test_rom_line_fw_is_the_firmware_arithmetic",
                  open(os.path.join(V6_SPEC, "tests", "test_v6.py")).read())


if __name__ == "__main__":
  unittest.main()
