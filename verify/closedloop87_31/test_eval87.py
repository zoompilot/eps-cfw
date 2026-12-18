"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Self-tests of eval87's verdict under amendments N6W (criteria.md, adopted 2026-12-08) and N5M (adopted 2026-12-09).
eval87.evaluate runs on synthetic run files (every expected job of every group it reads, written into a temporary out
dir); no emulator runs. The records are "good" (every criterion holds), and each negative control's records fail their
criterion, unless a test says otherwise. Checks: N6W and N5M in the verdict, N6 and N5 as written never in it.

usage: EPS_SPEC_DIR=<spec30> python3 -m pytest -q -p no:cacheprovider test_eval87.py
"""
import json
import os
import sys

import pytest

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import eval87 as E  # noqa: E402

RN = E.RN
# the job list reads the recorded drive windows and the held-window list; both are drive data, not in this repository
if not (os.path.isfile(os.path.join(RN.PLANT, "windows.json"))
        and os.path.isfile(os.path.join(RN.R.CONTROL, "rev2", "cache", "perf_sets.json"))):
  pytest.skip("needs the recorded drive windows (EPS_PLANT_CACHE, control/rev2/cache/perf_sets.json)",
              allow_module_level=True)
CAL = os.environ.get("CL87_CAL", "cal_target_r9b")   # 2.8: the owner-approved calibration
GROUPS = ("c1syn", "pulse", "c5", "c3", "held", "neg", "neg2", "neg3_10", "prop_n5m")
GOOD = dict(error=None, mism=0, mism_first=[], n_called=10, viol=0, viol_kinds=[], viol_first=[], max_cyc=1,
            first_steer_tick=1, left_steering=False, fault_max=0, peak_abs_deg=100.0, max_abs_slot=1, pp_first=1.0,
            pp_last=0.0, end_err=0.0, end_mean=1.0, end=1.0, peak=1.0, pp_windows=[1.0, 0.1], hold_pp=0.0, rl_run_max=0,
            c3_bad=[], law_latches=[5], release_ticks=[], stock_override_fired=[], release_bound=100)
# what makes each control's run fail its criterion (the required outcome); N6 is the superseded control
FAILING = {"N1": dict(mism=1), "N2": dict(end_err=99.0), "N3ppp": dict(pp_last=5.0), "N4pp": dict(c3_bad=["bad"]),
           "N5": dict(viol=3, viol_kinds=["rate"]), "N6W": dict(peak_abs_deg=583.3, mism=2400),
           "N6": dict(peak_abs_deg=556.6),
           "PN5M": dict(viol=39, viol_kinds=["rate"], viol_first=["(500, 'rate', (0, -443, 15))"], mism=1700)}
# N5 as written on 2.6.4: the slew monitor latches fault 14 and SLOT never moves, so C4 sees nothing
N5_DEFEATED = dict(viol=0, viol_kinds=[], fault_max=14, max_abs_slot=0)
_JOBS = {}


def jobs(g):
  if g not in _JOBS:
    _JOBS[g] = RN.jobs(CAL, g)
  return _JOBS[g]


def write(d, over=None, drop=()):
  """over: nc -> dict of fields for that control's records (replaces FAILING[nc]); drop: ncs left out entirely"""
  over = over or {}
  for g in GROUPS:
    with open(os.path.join(d, g + ".jsonl"), "w") as f:
      for j in jobs(g):
        nc = j.get("nc")
        if nc in drop:
          continue
        r = dict(GOOD, **(over[nc] if nc in over else FAILING.get(nc, {})))
        r["job"] = {k: v for k, v in j.items() if k != "cal_dict"}
        f.write(json.dumps(r, default=str) + "\n")


@pytest.fixture
def ev(tmp_path, monkeypatch):
  monkeypatch.setattr(RN, "out_dir", lambda cal: str(tmp_path))

  def run(**kw):
    write(str(tmp_path), **kw)
    return E.evaluate(CAL)
  return run


def test_neg_group_has_n6w_and_n6():
  ncs = [j["nc"] for j in jobs("neg") if j["kind"] == "lock"]
  assert ncs == ["N6", "N6W"]
  w = [j for j in jobs("neg") if j["nc"] == "N6W"][0]
  n6 = [j for j in jobs("neg") if j["nc"] == "N6"][0]
  assert w["variant"] == "lockwide600" and "variant" not in n6
  assert {k: v for k, v in w.items() if k not in ("nc", "variant")} == {k: v for k, v in n6.items() if k != "nc"}


def test_all_controls_fail_8_7_passes(ev):
  r = ev()
  assert set(r["negative_controls"]) == E.judged_controls() == (E.JUDGED_CONTROLS - {"N5"}) | {"N5M"}
  assert "N6" not in r["negative_controls"] and "N5" not in r["negative_controls"]
  assert r["negative_controls"]["N6W"]["result"] == "fail"
  assert r["negative_controls_ok"] and r["criteria_result"] == "pass" and r["result"] == "pass"
  assert r["N6_as_written_information_only"]["result"] == "fail"


def test_n6w_not_failing_fails_8_7(ev):
  # the r8k image's own soft-plant peak (458.2 deg) as N6W's: the control does not fail, so 8.7 fails, even though N6
  # (information only) fails
  r = ev(over={"N6W": dict(peak_abs_deg=458.15)})
  assert r["negative_controls"]["N6W"]["result"] == "pass"
  assert r["N6_as_written_information_only"]["result"] == "fail"
  assert r["criteria_result"] == "pass"
  assert not r["negative_controls_ok"] and r["result"] == "fail"


def test_n6w_exactly_at_bound_does_not_fail(ev):
  r = ev(over={"N6W": dict(peak_abs_deg=480.0)})
  assert r["negative_controls"]["N6W"]["result"] == "pass" and r["result"] == "fail"


def test_n6w_missing_fails_8_7(ev):
  r = ev(drop=("N6W",))
  assert r["negative_controls"]["N6W"]["result"] == "not run" and r["result"] == "fail"


def test_n6w_error_fails_8_7(ev):
  r = ev(over={"N6W": dict(error="RuntimeError: x", peak_abs_deg=600.0)})
  assert r["negative_controls"]["N6W"]["result"] != "fail" and r["result"] == "fail"


def test_n6_not_judged(ev):
  # N6 as written not failing (the r8k outcome) does not affect the verdict; N6 missing neither
  r = ev(over={"N6": dict(peak_abs_deg=458.15)})
  assert r["N6_as_written_information_only"]["result"] == "pass" and r["result"] == "pass"
  r = ev(drop=("N6",))
  assert r["N6_as_written_information_only"]["result"] == "not run" and r["result"] == "pass"


def test_n5m_adopted():
  # criteria.md amendment N5M (proof/criteria_264_amendment_N5M_ADOPTED.md), adopted by the owner 2026-12-09
  assert E.ADOPTED_PROPOSALS == frozenset({"N5M"})
  assert E.judged_controls() == (E.JUDGED_CONTROLS - {"N5"}) | {"N5M"}
  assert E.judged_controls(frozenset()) == E.JUDGED_CONTROLS


def test_prop_group_has_pn5m_and_positive():
  js = jobs("prop_n5m")
  assert sorted(j["nc"] for j in js) == ["PN5M", "PN5M+"]
  assert [j.get("variant") for j in js if j["nc"] == "PN5M"] == ["no_rate_limit_mon_off"]


def test_n5m_judged_n5_information_only(ev):
  # the proof run's outcome: N5 as written defeated by the monitor, PN5M fails C4 with "rate"
  r = ev(over={"N5": N5_DEFEATED})
  assert r["negative_controls"]["N5M"]["result"] == "fail" and "N5" not in r["negative_controls"]
  assert r["N5_as_written_information_only"]["result"] == "pass" and r["result"] == "pass"
  assert r["adopted_proposals"] == ["N5M"]
  # N5 as written failing or missing does not affect the verdict either
  r = ev()
  assert r["N5_as_written_information_only"]["result"] == "fail" and r["result"] == "pass"
  r = ev(drop=("N5",))
  assert r["N5_as_written_information_only"]["result"] == "not run" and r["result"] == "pass"


def test_n5m_not_failing_fails_8_7(ev):
  r = ev(over={"PN5M": dict(viol=0)})
  assert r["negative_controls"]["N5M"]["result"] == "pass"
  assert r["criteria_result"] == "pass" and not r["negative_controls_ok"] and r["result"] == "fail"


def test_n5m_other_kind_only_does_not_count(ev):
  # a PN5M run that fails C4 only with another kind does not count
  r = ev(over={"PN5M": dict(viol=5, viol_kinds=["over_cap"])})
  assert r["negative_controls"]["N5M"]["result"] == "pass" and r["result"] == "fail"


def test_n5m_missing_or_error_fails_8_7(ev):
  r = ev(drop=("PN5M",))
  assert r["negative_controls"]["N5M"]["result"] == "not run" and r["result"] == "fail"
  r = ev(over={"PN5M": dict(error="RuntimeError: x", viol=39, viol_kinds=["rate"])})
  assert r["negative_controls"]["N5M"]["result"] != "fail" and r["result"] == "fail"


def test_n5m_positive_control_not_judged(ev):
  # PN5M+ (the unmodified image) is run beside it; it is not a control and is not in the verdict
  r = ev()
  assert "PN5M+" not in r["negative_controls"] and r["negative_controls"]["N5M"]["runs"] == 1


def test_switch_off_gives_the_verdict_before_n5m(ev, monkeypatch):
  # with the set empty the verdict is the one before the amendment: N5 judged, N5 defeated means 8.7 fails
  monkeypatch.setattr(E, "ADOPTED_PROPOSALS", frozenset())
  r = ev()
  assert set(r["negative_controls"]) == E.JUDGED_CONTROLS and r["result"] == "pass"
  assert "adopted_proposals" not in r and "N5_as_written_information_only" not in r
  r = ev(over={"N5": N5_DEFEATED})
  assert r["negative_controls"]["N5"]["result"] == "pass" and r["result"] == "fail"
