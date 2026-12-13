"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Revision 2.5.1 property: random state-block corruption over the closed-loop golden scenarios never makes the spec
steer on words that were not checked before use on that call (steer() raises SpecError if it would). Each run replays
one golden's inputs with extra pokes: at random ticks, a random field of the state block gets a random bit flipped
(flags: also a forced 0/1 flip), sometimes two fields at once. Counts WidthError (a word outside the width proof) and
ValueError (a corrupted field that does not fit its telemetry byte) separately: neither is a steering call.

  run(cls, n_runs_per_scenario, seed) -> dict of counts and the first examples
  python tests/poke_property.py [runs per scenario] [seed]
"""
import json
import os
import random
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(HERE))
import angle_ref_mazda as A  # noqa: E402
import consts as C  # noqa: E402
import scenarios as S  # noqa: E402

GOLD = os.path.join(HERE, "golden")
FLAGS = ("mode_class", "armed", "steering", "law_latched", "ref_latched", "req_mode", "fault", "cal_state")
FIELDS = sorted(k for k, (o, kind) in C.STATE_FIELDS.items() if kind != "b8")


def _pokes(rng):
  out = []
  for _ in range(1 if rng.random() < 0.7 else 2):
    if rng.random() < 0.5:
      name = rng.choice(FLAGS)
      out.append([name, 1 if rng.random() < 0.6 else 1 << rng.randrange(8)])
    else:
      name = rng.choice(FIELDS)
      bits = 8 * A.SIZE[C.STATE_FIELDS[name][1]]
      out.append([name, 1 << rng.randrange(bits)])
  return out


def docs():
  for name in sorted(S.SCENARIOS):
    yield name, json.load(open(os.path.join(GOLD, f"ticks_{name}.json")))


def run(cls=None, n=2, seed=0x2510):
  cls = cls or A.AngleRef
  rng = random.Random(seed)
  res = {"runs": 0, "pokes": 0, "ticks": 0, "spec_error": 0, "width_error": 0, "value_error": 0,
         "state_faults_after_poke": 0,
         "examples": []}
  for name, doc in docs():
    base = S.dec_inputs(doc["inputs"])
    fill = bytes.fromhex(doc["init_fill"]) if doc["init_fill"] else None
    for _ in range(n):
      ref = S.make_ref(cls, cal_overrides=doc["cal_overrides"], fill=fill)
      ticks = sorted(rng.sample(range(40, len(base)), min(6, len(base) - 40)))
      res["runs"] += 1
      hist = []
      for t, inp in enumerate(base):
        inp = dict(inp)
        if t in ticks:
          p = _pokes(rng)
          hist.append((t, p))
          inp["poke"] = list(inp.get("poke", [])) + p
          res["pokes"] += 1
        try:
          o = ref.tick(inp)
        except A.SpecError as e:
          res["spec_error"] += 1
          if len(res["examples"]) < 8:
            res["examples"].append((name, t, hist, f"SpecError {e}"))
          break
        except (A.WidthError, ValueError) as e:
          k = "width_error" if isinstance(e, A.WidthError) else "value_error"
          res[k] += 1
          res.setdefault(k + "_fields", []).append(sorted({f for _, pk in hist for f, _ in pk}))
          if len(res["examples"]) < 8:
            res["examples"].append((name, t, hist, f"{type(e).__name__} {e}"))
          break
        res["ticks"] += 1
        if t in ticks and o.get("reason") == C.R_STATE_FAULT:
          res["state_faults_after_poke"] += 1
  return res


if __name__ == "__main__":
  import negative_controls as NC  # noqa: E402
  n = int(sys.argv[1]) if len(sys.argv) > 1 else 10
  seed = int(sys.argv[2], 0) if len(sys.argv) > 2 else 0x2510
  for cls in (A.AngleRef, NC.StateGateModeOnly, NC.StateCheckOnlyAfterMode1):
    r = run(cls, n, seed)
    print(cls.__name__, {k: v for k, v in r.items() if k != "examples" and not k.endswith("_fields")})
    for k in ("width_error_fields", "value_error_fields"):
      if k in r:
        print("   ", k, r[k])
    for e in r["examples"][:8]:
      print("   ", e)
