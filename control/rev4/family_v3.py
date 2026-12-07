"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

rev4 plant family v3 = family v2 (control/rev3/cache/family_v2.json, read-only, every member unchanged) plus eight
members that differ from v2_nom only at the 37.5 m/s node (the 30-45 m/s band), built from the rev4 refit on the new
hands-off data (cache/fit4_refit.json, dev) and its held profile CIs (cache/fit4_profile.json, 'fit|<group>'):
  v3_fit                 the dev fit (M2s: k J c sigma Fc Fr wr)
  v3_J_lo / v3_J_hi      J at the held 90 % CI ends
  v3_damp_lo / _hi       c and Fr together at the held CI ends
  v3_fric_lo / _hi       Fc and Fr together at the held CI ends
  v3_k_hi                k at the held CI upper end (the lower end is the fit itself)
Why: criteria C3's rule fired on damping (the held CI of c around the fit, 0.045-0.063, lies wholly above v2's
supported c at 37.5 m/s, 0.030-0.035); the fit is a different point of a correlated parameter set (much less Dahl
presliding, more rate friction), not a shift of v2_nom alone, so v2 is kept whole and v3 adds the new region.
Class "supported" (the held data cannot reject them). Frozen into cache/family_v3.json by `python family_v3.py build`.
"""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
R3 = os.path.join(os.path.dirname(HERE), "rev3")
if R3 not in sys.path:
  sys.path.insert(0, R3)
import plantv2 as P2  # noqa: E402
import family_v2 as F2  # noqa: E402

FROZEN = os.path.join(HERE, "cache", "family_v3.json")
NODE_I = len(P2.V_NODES) - 1          # 37.5 m/s


def build():
  fit = json.load(open(os.path.join(HERE, "cache", "fit4_refit.json")))["fit"]
  prof = json.load(open(os.path.join(HERE, "cache", "fit4_profile.json")))
  ci = {g: prof[f"fit|{g}"]["held_ci"] for g in ("J", "damp", "fric", "k")}
  members = {k: v for k, v in F2._F["members"].items()}
  cls = dict(F2._F["cls"])
  nom = members["v2_nom"]

  def at37(**scale):
    m = {k: list(v) for k, v in nom.items()}
    for k in P2.PNAMES:
      m[k][NODE_I] = float(fit.get(k, 0.0))
    for k, s in scale.items():
      m[k][NODE_I] *= s
    m["d"][NODE_I] = 0.0
    return m
  new = {
    "v3_fit": at37(),
    "v3_J_lo": at37(J=ci["J"][0]), "v3_J_hi": at37(J=ci["J"][1]),
    "v3_damp_lo": at37(c=ci["damp"][0], Fr=ci["damp"][0]), "v3_damp_hi": at37(c=ci["damp"][1], Fr=ci["damp"][1]),
    "v3_fric_lo": at37(Fc=ci["fric"][0], Fr=ci["fric"][0]), "v3_fric_hi": at37(Fc=ci["fric"][1], Fr=ci["fric"][1]),
    "v3_k_hi": at37(k=ci["k"][1]),
  }
  members.update(new)
  for k in new:
    cls[k] = "supported"
  json.dump(dict(members=members, cls=cls, ci=ci, fit=fit, base="family_v2.json + 37.5 m/s node from fit4"),
            open(FROZEN, "w"), indent=1)
  print("family v3 frozen:", len(members), "members;", {k: [round(v[k][NODE_I], 4) for k in ("J", "k", "c", "Fc", "Fr")] for k, v in new.items()})


_F = json.load(open(FROZEN)) if os.path.exists(FROZEN) else None
NAMES = list(_F["members"]) if _F else []
CLASS = dict(_F["cls"]) if _F else {}
NEW = [n for n in NAMES if n.startswith("v3_")]
PERF_SET = list(F2.PERF_SET) + ["v3_fit", "v3_J_lo", "v3_damp_lo", "v3_fric_hi", "v3_k_hi"]


def delay_at(name, v):
  m = _F["members"][name]
  i = max([j for j, x in enumerate(P2.V_NODES) if x <= v] or [0])
  return float(m["d"][i])


def params(name, v):
  m = _F["members"][name]
  P = {k: P2.interp(v, m[k]) for k in P2.PNAMES}
  P["d"] = delay_at(name, v)
  return P


def make(name, v=None):
  m = _F["members"][name]
  d = max(m["d"]) if v is None else delay_at(name, v)
  p = P2.V2Params(name=name, delay_s=d, note=CLASS[name], **{k: tuple(m[k]) for k in P2.PNAMES})
  return P2.PlantV2(p)


if __name__ == "__main__" and len(sys.argv) > 1 and sys.argv[1] == "build":
  build()
