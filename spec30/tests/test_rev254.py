"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Revision 2.5.4: a 0x6B2 that can_transmit refuses while the previous 0x6B2 is still in its mailbox (pending halfword
0xFFF8A966 reads 2) and whose counter is not 0 hands its counter and page back, and this tick's 0x6B3 is not handed
over (AngleRef.tx_hand_back, protocol 3.0). Every other refusal changes no cave state. BUILD_ID 0x0B. The 2.5.3
goldens reproduce at BUILD 0x0A (ticks_tx_refused under the 2.5.3 transmit rule, negative_controls.TxNoHandBack).
"""
import json
import os
import random

import pytest

import angle_ref_mazda as A
import consts as C
import lkas_model as L
import negative_controls as NC
import scenarios as S
from helpers import random_sequence
from test_rev21 import Receiver, bus

GOLD = os.path.join(os.path.dirname(os.path.abspath(__file__)), "golden")
REV253 = os.path.join(GOLD, "rev253")
FAST, SLOW = C.TX_HANDLE_FAST, C.TX_HANDLE_SLOW


def load(fn, d=GOLD):
  return json.load(open(os.path.join(d, fn)))


def replay_doc(doc, cls=None):
  fill = bytes.fromhex(doc["init_fill"]) if doc["init_fill"] else None
  return S.replay(S.make_ref(cls, cal_overrides=doc["cal_overrides"], fill=fill), S.dec_inputs(doc["inputs"]))


def ctr6b2(r):
  return int(r["tx_6b2"][13], 16)


def ctr6b3(r):
  return int(r["tx_6b3"][1], 16)


def page6b3(r):
  return int(r["tx_6b3"][2:4], 16) >> 5


def test_build_id():
  assert C.BUILD_ID == 0x0B


# ---- 2.5.3 goldens at BUILD 0x0A ----------------------------------------------------------------------------------------
@pytest.mark.parametrize("fn", sorted(f for f in os.listdir(REV253) if f.startswith("ticks_")))
def test_rev253_ticks_reproduced_at_build_10(fn, monkeypatch):
  monkeypatch.setattr(C, "BUILD_ID", 0x0A)
  doc = load(fn, REV253)
  cls = NC.TxNoHandBack if fn == "ticks_tx_refused.json" else None
  assert replay_doc(doc, cls) == doc["expect"]


def test_rev253_tx_refused_differs_under_the_new_rule(monkeypatch):
  """The old ticks_tx_refused inputs (no pending halfword given: Mem holds 2 after the first accept) now hand back."""
  monkeypatch.setattr(C, "BUILD_ID", 0x0A)
  doc = load("ticks_tx_refused.json", REV253)
  assert replay_doc(doc) != doc["expect"]


@pytest.mark.parametrize("fn", sorted(f for f in os.listdir(REV253) if f.startswith("seed_")))
def test_rev253_seed_reproduced_at_build_10(fn, monkeypatch):
  monkeypatch.setattr(C, "BUILD_ID", 0x0A)
  doc = load(fn, REV253)
  assert L.replay(doc["cal"], L.dec(doc["inputs"])) == doc["expect"]


def test_only_build_byte_and_tx_refused_changed():
  """Every 2.5.4 golden other than ticks_tx_refused equals its 2.5.3 copy except the BUILD byte of IDENT pages."""
  for fn in sorted(os.listdir(REV253)):
    if fn == "ticks_tx_refused.json":
      continue
    old, new = load(fn, REV253), load(fn, os.path.join(os.path.dirname(REV253), "rev254"))   # 2.6.0: frozen 2.5.4
    assert old["inputs"] == new["inputs"], fn
    for a, b in zip(old["expect"], new["expect"]):
      if a == b:
        continue
      assert set(a) == set(b) and {k for k in a if a[k] != b[k]} == {"tx_6b3"}, (fn, a, b)
      x, y = bytes.fromhex(a["tx_6b3"]), bytes.fromhex(b["tx_6b3"])
      assert x[1] >> 5 == C.PAGE_IDENT and x[4] == 0x0A and y[4] == 0x0B and x[:4] == y[:4] and x[5:7] == y[5:7], fn


# ---- the new ticks_tx_refused golden -----------------------------------------------------------------------------------
@pytest.fixture(scope="module")
def tx():
  doc = load("ticks_tx_refused.json")
  ins = S.dec_inputs(doc["inputs"])
  plain = [{k: v for k, v in i.items() if k not in ("tx_refuse", "tx_pend_fast", "tx_pend_slow")} for i in ins]
  return {"rows": doc["expect"], "ins": ins, "base": S.replay(S.make_ref(), plain)}


def frames(rows, lo=0, hi=None):
  return [(t, r) for t, r in enumerate(rows[:hi]) if t >= lo and "tx_6b2" in r]


def test_golden_is_regenerated_from_the_scenario(tx):
  assert S.replay(S.make_ref(), S.sc_tx_refused()) == tx["rows"]


def test_control_path_equals_the_run_without_refusals(tx):
  strip = lambda rows: [{k: v for k, v in r.items() if not k.startswith("tx_")} for r in rows]  # noqa: E731
  assert strip(tx["rows"]) == strip(tx["base"])


def test_frames_built_on_the_same_ticks(tx):
  assert [t for t, _ in frames(tx["rows"])] == [t for t, _ in frames(tx["base"])]


def test_restart_frames_never_handed_back(tx):
  """Ticks 0 and 3: both counter-0 frames refused with our own frame pending; the run still goes 0, 0, 1, 2."""
  f = frames(tx["rows"], 0, 12)
  assert [t for t, _ in f] == [0, 3, 6, 9]
  assert [ctr6b2(r) for _, r in f] == [0, 0, 1, 2]
  assert [r.get("tx_refused") for _, r in f[:2]] == [[FAST, SLOW], [FAST, SLOW]]
  assert all("tx_6b3" in r for _, r in f[:2])        # no hand-back, so the 0x6B3 is still handed over (refused)
  assert [{k: v for k, v in r.items() if k != "tx_refused"} for _, r in f] == [r for _, r in frames(tx["base"], 0, 12)]


def test_busy_refusal_hands_counter_and_page_back(tx):
  """Tick 99: refused busy, counter c; its 0x6B3 not handed over; tick 102 carries c and the page tick 99 would have."""
  r99, r102 = tx["rows"][99], tx["rows"][102]
  b99 = tx["base"][99]
  assert r99["tx_refused"] == [FAST] and "tx_6b3" not in r99
  assert ctr6b2(r102) == ctr6b2(r99) == ctr6b2(b99)
  assert ctr6b3(r102) == ctr6b2(r99) and page6b3(r102) == page6b3(b99)


def test_mailbox_free_refusal_consumes_the_counter(tx):
  """Tick 120: refused with the pending halfword 0xFFFF (offline / group off): the 2.5.3 behaviour, a jump on the wire."""
  r120, r123 = tx["rows"][120], tx["rows"][123]
  assert r120["tx_refused"] == [FAST] and "tx_6b3" in r120
  assert ctr6b2(r123) == ctr6b2(r120) % 15 + 1


def test_6b3_alone_refused_changes_nothing(tx):
  """Tick 129: only the 0x6B3 refused: counters continue, the page is lost."""
  r129, r132 = tx["rows"][129], tx["rows"][132]
  assert r129["tx_refused"] == [SLOW]
  assert ctr6b2(r132) == ctr6b2(r129) % 15 + 1
  assert page6b3(r132) != page6b3(r129)


def test_two_busy_refusals_in_a_row(tx):
  f = dict(frames(tx["rows"], 150, 160))
  assert f[150]["tx_refused"] == [FAST] and f[153]["tx_refused"] == [FAST] and "tx_refused" not in f[156]
  assert ctr6b2(f[150]) == ctr6b2(f[153]) == ctr6b2(f[156])
  assert "tx_6b3" not in f[150] and "tx_6b3" not in f[153] and ctr6b3(f[156]) == ctr6b2(f[156])


def test_counter_one_hands_back_to_fifteen(tx):
  """The busy refusal of a counter-1 frame: ctr_fast = 15, so the next frame carries 1 again."""
  hits = [t for t, r in frames(tx["rows"], 160, 280) if r.get("tx_refused") == [FAST]]
  assert len(hits) == 1
  t = hits[0]
  assert ctr6b2(tx["rows"][t]) == 1 and ctr6b2(tx["rows"][t + 3]) == 1
  ref = S.make_ref()
  for i, inp in enumerate(tx["ins"][:t + 1]):
    ref.tick(dict(inp))
  assert ref.st("ctr_fast") == ref.st("ctr_slow") == 15


def test_jammed_bus_freezes_only_the_counter(tx):
  """From tick 280 every pair is refused busy: the counter stays, no 0x6B3 is handed over, control equals the base."""
  f = frames(tx["rows"], 280)
  assert len(f) >= 12 and len({ctr6b2(r) for _, r in f}) == 1
  assert all(r["tx_refused"] == [FAST] and "tx_6b3" not in r for _, r in f)
  assert [r["tx_6b2"][:12] for _, r in f] == [r["tx_6b2"][:12] for _, r in frames(tx["base"], 280)]


def test_wire_counter_continuous_across_busy_refusals(tx):
  """On the bus (frames accepted), the 0x6B2 counter jumps only after the mailbox-free refusal at tick 120."""
  seq = bus(tx["rows"])
  jumps = [(t0, t1) for (t0, a), (t1, b) in zip(seq, seq[1:])
           if A.decode_fast(b)["ctr"] not in (0, A.decode_fast(a)["ctr"] % 15 + 1)]
  assert [t1 for _, t1 in jumps] == [123]


def test_strict_receiver_stays_fresh_through_busy_refusals(tx):
  """The 2.1 receiver contract (no skip tolerance): every accepted frame after a busy refusal is fresh; only the jump
  after the mailbox-free refusal and the restart are not."""
  rx = Receiver()
  states = [(t, rx.frame(b)) for t, b in bus(tx["rows"])]
  not_fresh = [t for t, ok in states if not ok and 60 < t < 280]
  assert not_fresh == [123, 126], not_fresh


def test_hand_back_writes_only_counters_and_page(tx):
  """At tick 99 the state block differs from the no-refusal run only in ctr_fast, ctr_slow and page_ix."""
  a, b = S.make_ref(), S.make_ref()
  for i in range(100):
    inp = tx["ins"][i]
    a.tick(dict(inp))
    b.tick({k: v for k, v in inp.items() if k != "tx_refuse"})
  sa, sb = a.mem.rd_bytes(C.STATE_BASE, C.STATE_SIZE), b.mem.rd_bytes(C.STATE_BASE, C.STATE_SIZE)
  d = {i for i in range(C.STATE_SIZE) if sa[i] != sb[i]}
  names = {n for n, (off, k) in C.STATE_FIELDS.items() for i in d if off <= i < off + A.SIZE.get(k, 8)}
  assert names == {"ctr_fast", "ctr_slow", "page_ix"}, names


def test_hand_back_writes_no_stock_ram():
  ref = S.make_ref()
  ins = S.sc_tx_refused()
  for i, inp in enumerate(ins):
    o = ref.tick(dict(inp))
    if i == 99:
      assert o["tx_refused"] == [FAST] and o["tx_sent"] == []
      assert sorted(o["tx_writes"]) == [(C.TX_BUF[FAST], 8)]
      break


@pytest.mark.parametrize("pend", [0xFFFF, 0x0000, SLOW, 0x7E7E])
def test_any_other_pending_value_changes_nothing(pend):
  ins = S.sc_engage_step()
  t = 99
  ins[t] = dict(ins[t], tx_refuse=[FAST], tx_pend_fast=pend)
  plain = S.replay(S.make_ref(), S.sc_engage_step())
  got = S.replay(S.make_ref(), ins)
  assert got[:t] == plain[:t] and got[t + 1:] == plain[t + 1:]
  assert got[t] == dict(plain[t], tx_refused=[FAST])


@pytest.mark.parametrize("seed", range(6))
def test_random_refusals_keep_the_invariants(seed):
  """Random sequences with random refusals and pending values: counters stay in 0..15, a hand-back happens exactly when
  the rule says, and the control records equal the run without refusals."""
  rng = random.Random(0x7B54 + seed)
  seq = random_sequence(rng, 500)
  rr = random.Random(seed)
  refused = []
  for inp in seq:
    if rr.random() < 0.08:
      inp["tx_refuse"] = rr.choice([[FAST], [SLOW], [FAST, SLOW]])
      inp["tx_pend_fast"] = rr.choice([FAST, FAST, 0xFFFF, 0x7E7E])
  a, b = S.make_ref(), S.make_ref()
  for inp in seq:
    pre_pend = a.mem.rd(C.TX_PEND[FAST], "u16") if "tx_pend_fast" not in inp else inp["tx_pend_fast"]
    oa = a.tick(dict(inp))
    ob = b.tick({k: v for k, v in inp.items() if k not in ("tx_refuse", "tx_pend_fast")})
    if not oa["called"]:
      continue
    assert (oa["reason"], oa["slot"], oa["slot_written"]) == (ob["reason"], ob["slot"], ob["slot_written"])
    assert 0 <= a.st("ctr_fast") <= 15 and a.st("ctr_slow") == a.st("ctr_fast")
    c = oa["tx_fast"][6] & 0xF
    want = (bool(oa["tx_pending"] & 1) and FAST in inp.get("tx_refuse", ()) and c != 0 and pre_pend == FAST)
    got = FAST in oa["tx_refused"] and SLOW not in oa["tx_sent"] + oa["tx_refused"] and bool(oa["tx_pending"] & 2)
    assert want == got, (want, got)
    refused.append(oa["tx_refused"])
  assert any(refused)


# ---- negative controls ------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("cls", NC.TX_HAND_BACK + [NC.TxRefusalChangesState], ids=lambda c: c.__name__)
def test_hand_back_controls_caught_by_the_golden(cls):
  assert "golden:tx_refused" in NC.detect_golden(cls)
