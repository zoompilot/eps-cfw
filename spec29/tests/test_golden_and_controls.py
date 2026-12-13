"""Golden vectors (regression of this spec, replayed by the firmware bench later) and the negative controls."""
import json
import os

import pytest

import gen_golden
import negative_controls as NC
import scenarios as S
from scenarios import A, C

GOLD = os.path.join(os.path.dirname(__file__), "golden")


@pytest.mark.parametrize("name", sorted(S.SCENARIOS))
def test_golden_ticks(name):
  doc = json.load(open(os.path.join(GOLD, f"ticks_{name}.json")))
  fill = bytes.fromhex(doc["init_fill"]) if doc["init_fill"] else None
  ref = S.make_ref(cal_overrides=doc["cal_overrides"], fill=fill)
  got = S.replay(ref, S.dec_inputs(doc["inputs"]))
  assert got == doc["expect"]


@pytest.mark.parametrize("name", sorted(S.SCENARIOS))
def test_golden_inputs_regenerate(name):
  fn, fill, cal = S.SCENARIOS[name]
  doc = json.load(open(os.path.join(GOLD, f"ticks_{name}.json")))
  assert S.enc_inputs(fn()) == doc["inputs"] and doc["cal_overrides"] == cal


def test_sign_example():
  doc = json.load(open(os.path.join(GOLD, "sign_example.json")))
  assert doc == gen_golden.sign_example()
  slots = [r["slot_native"] for r in doc["rows"]]
  assert slots[0] <= 0 and slots[-1] < 0 and all(b <= a for a, b in zip(slots, slots[1:]))


def test_spec_is_clean_under_detectors():
  assert NC.detect(A.AngleRef) == []
  assert NC.detect_checksum_variant(A.checksum_243) == []


@pytest.mark.parametrize("cls", NC.VARIANTS, ids=lambda c: c.__name__)
def test_negative_control_caught(cls):
  assert NC.detect(cls), f"{cls.__name__} not caught by any vector"


def test_negative_control_checksum_caught():
  assert NC.detect_checksum_variant(NC.checksum_no_p13)


def test_spec_rules_clean_under_detectors():
  assert NC.detect_validator(C.validate_cal) == [] and NC.detect_placeholders(C.placeholders) == []


@pytest.mark.parametrize("fn", NC.VALIDATOR_VARIANTS, ids=lambda f: f.__name__)
def test_negative_control_validator_caught(fn):
  assert NC.detect_validator(fn)


def test_negative_control_placeholders_by_value_caught():
  assert NC.detect_placeholders(NC.placeholders_by_value)


def test_scenarios_cover_every_reason():
  seen = set()
  for name in S.SCENARIOS:
    doc = json.load(open(os.path.join(GOLD, f"ticks_{name}.json")))
    seen |= {r["reason"] for r in doc["expect"] if "reason" in r}
  missing = set(C.REASON_NAMES) - seen
  assert missing <= {C.R_CAL_INVALID} | (set() if C.REV27_LAW else {C.R_TRACK_FAULT})  # CAL_INVALID: unit tests; TRACK_FAULT: 2.8 only
