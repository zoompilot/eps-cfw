"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

car_refusals and V6's own calibration words: every word unconfirmed, with another value, or confirmed without a source is refused; planted one by one.
"""
import consts as C


def full(cal):
  flat = lambda v: tuple(v) if isinstance(v, (list, tuple)) else v
  return {k: (flat(cal[k] if k in cal else cal["_cal6"][k]), "TEST ONLY, no confirmation") for k in C.V6_OWN}


def named(out):
  return {k for _, names in out for k in names}


def test_the_owners_values_are_r_s1s_alone():
  assert set(C.V6_OWN_CONFIRMED) == set(C.V6_OWN)
  assert C.car_refusals(C.v6_cal("R-S1")[0]) == []
  for name in set(C.V6_CALS) - {"R-S1"}:
    assert named(C.v6_own_refusals(C.v6_cal(name)[0])), name
  assert not C.v6_for_car("R-S1")
  assert [C.v6_for_car("R-S1", sha) for sha in C.V6_HOLD_LIFTED_FOR] == [True, True] and set(C.V6_HOLD_LIFTED_FOR) == set(C.V6_OVER_REL_T0)
  for sha in C.V6_HOLD_LIFTED_FOR:      # for these bytes and no more than their two numbers
    assert C.v6_over_ok(sha, 1850, 1887) and not C.v6_over_ok(sha, 1851, 1887) and not C.v6_over_ok(sha, 1850, 1888) and not C.v6_over_ok("0" + sha[1:], 1850, 1887)


def test_each_word_planted():
  cal, _ = C.v6_cal("R-S1")
  ok = full(cal)
  assert C.v6_own_refusals(cal, ok) == []
  for k in C.V6_OWN:
    v = ok[k][0]
    other = (v[0] + 1,) + v[1:] if isinstance(v, tuple) else v + 1
    for bad in ({q: w for q, w in ok.items() if q != k}, dict(ok, **{k: (v, "")}), dict(ok, **{k: v}), dict(ok, **{k: (other, "TEST ONLY")})):
      assert named(C.v6_own_refusals(cal, bad)) == {k}, k


def test_the_inherited_tag_is_gone():
  cal, _ = C.v6_cal("R-S1")
  assert "owner confirmed" not in cal["_tags"]["v53_en"] and "V6_OWN_CONFIRMED" in cal["_tags"]["v53_en"]
  import cal_sources as CS
  if list(cal["clamp_row"]) == list(CS.load(C.V6_MAIN_SOURCE)["clamp_row"]):      # V5.2's own row: no value of V6's own, so no tag of V6's
    assert "clamp_row" not in cal["_tags"]
  else:
    assert "V6_OWN_CONFIRMED" in cal["_tags"]["clamp_row"]


def test_v53_is_untouched():
  import cal_sources as CS
  assert C.v6_own_refusals(CS.load("cal_target_r9g")) == []
