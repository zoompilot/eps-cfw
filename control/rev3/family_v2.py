"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

rev3 plant family v2: members built from the dev fits (cache/select.json, cache/bracket_<band>.json,
cache/fitdip_<band>.json). Speed nodes as plant_model (1.5 / 4.5 / 8 / 12.5 / 17.5 / 22.5 / 27.5 / 37.5 m/s) take the
bands 3-6 / 3-6 / 6-10 / 10-15 / 15-20 / 20-25 / 25-30 / 30-45. Values are frozen into cache/family_v2.json by
`python family_v2.py build` so later refits cannot move them.

Supported ("supported", the data cannot reject them; bracket.py's rule, one parameter at a time):
  v2_nom        joint fit (5 s moving prediction x FRF), class chosen on dev
  v2_k_lo/hi    k at the low / high end of: bracket range U plant_k review interval U flat-road (+roll) value
  v2_damp_lo/hi damping (c and the rate-friction Fr) at the bracket ends
  v2_fric_lo/hi friction plateau (Fc and Fr) at the bracket ends
  v2_J_lo/hi    inertia at the bracket ends
  v2_d_hi       input delay at the bracket upper end
  v2_dip        J3 fitted to the FRF alone including the 0.9-1.6 Hz dip (fitdip.py); supported only where its time-
                domain error passes the bracket threshold, else it is listed as stress "s_dip"
Stress ("stress", beyond the data, each labelled with how far):
  s_k_half      k x 0.5 of v2_k_lo (2x softer than anything supported)
  s_k_old       k = the old family nominal's k per node, v2 friction (2.5-3.2x softer at 17.5-22.5 m/s)
  s_damp_half   damping and rate friction x 0.5 of v2_damp_lo
  s_delay       delay = v2_d_hi + 24 ms
  s_J_x3        J x 3 of v2_J_hi
  s_corner      v2_k_lo, v2_damp_lo, v2_J_hi and v2_d_hi together (each at its own supported end; jointly untested)
"""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import plantv2 as P2  # noqa: E402

NODE_BAND = ["3-6", "3-6", "6-10", "10-15", "15-20", "20-25", "25-30", "30-45"]
REVIEW_K = {"10-15": (21, 43), "15-20": (28, 43), "20-25": (41, 53), "25-30": (45, 59), "30-45": (58, 107),
            "6-10": (17, 50), "3-6": (7, 49)}
REVIEW_K_FLAT = {"10-15": 35, "15-20": 46, "20-25": 60, "25-30": 65, "30-45": 79, "6-10": 36, "3-6": 32}
OLD_NOMINAL_K = (12.3893, 15.69864, 18.67251, 21.55088, 20.11369, 17.38438, 36.38672, 43.84506)   # plant_model [read]
FROZEN = os.path.join(HERE, "cache", "family_v2.json")
SUPPORTED = ["v2_nom", "v2_k_lo", "v2_k_hi", "v2_damp_lo", "v2_damp_hi", "v2_fric_lo", "v2_fric_hi", "v2_J_lo", "v2_J_hi",
             "v2_d_hi", "v2_dip"]
STRESS = ["s_k_half", "s_k_old", "s_damp_half", "s_delay", "s_J_x3", "s_corner"]


def _load(p):
  return json.load(open(p)) if os.path.exists(p) else None


def build():
  sel = _load(os.path.join(HERE, "cache", "select.json"))
  members = {}
  cls = {}
  delay_hi = 0.0
  per_node = []
  for b in NODE_BAND:
    P = dict(sel[b]["P"])
    P.setdefault("ka", 0.0)
    P.setdefault("tau_a", 0.0)
    P.setdefault("d", 0.0)
    br = _load(os.path.join(HERE, "cache", f"bracket_{b}.json"))
    dip = _load(os.path.join(HERE, "cache", f"fitdip_{b}.json"))
    sc = (br or {}).get("scans", {})
    def rng_of(w, one):
      ok = [r["x"] for r in (sc.get(w) or {}).get("rows", []) if r["ok"]] + [one]    # the nominal is always inside
      return [min(ok), max(ok)]
    rng = {w: rng_of(w, 0.0 if w == "d" else 1.0) for w in ("k", "damp", "fric", "J", "d")}
    # k: bracket range united with the review's held interval and flat-road value; 3-6 m/s the review calls
    # undetermined (7-49), so there the bracket alone sets the supported range (s_k_half covers below)
    k_lo = P["k"] * rng["k"][0] if b == "3-6" else min(P["k"] * rng["k"][0], REVIEW_K[b][0])
    k_hi = P["k"] * rng["k"][1] if b == "3-6" else max(P["k"] * rng["k"][1], REVIEW_K[b][1], REVIEW_K_FLAT[b])
    dmp, frc, jj, dd = rng["damp"], rng["fric"], rng["J"], rng["d"]
    dip_ok = bool(dip and br and dip["r5"] <= br["r5_ratio_thr"] * br["r5"])
    per_node.append(dict(band=b, P=P, k_lo=k_lo, k_hi=k_hi, damp=dmp, fric=frc, J=jj, d=dd, dip=dip["P"] if dip else None,
                         dip_ok=dip_ok))
    delay_hi = max(delay_hi, P["d"] + dd[1])

  def member(f):
    rows = [f(n, i) for i, n in enumerate(per_node)]
    return {k: [r[k] for r in rows] for k in P2.PNAMES} | {"d": [r.get("d", 0.0) for r in rows]}

  def nom(n, i):
    return dict(n["P"])

  def mod(**kw):
    def f(n, i):
      Q = dict(n["P"])
      for k, fn in kw.items():
        Q[k] = fn(n, Q, i)
      return Q
    return f
  members["v2_nom"] = member(nom)
  members["v2_k_lo"] = member(mod(k=lambda n, Q, i: n["k_lo"], ka=lambda n, Q, i: Q["ka"] * n["k_lo"] / Q["k"]))
  members["v2_k_hi"] = member(mod(k=lambda n, Q, i: n["k_hi"], ka=lambda n, Q, i: Q["ka"] * n["k_hi"] / Q["k"]))
  members["v2_damp_lo"] = member(mod(c=lambda n, Q, i: Q["c"] * n["damp"][0], Fr=lambda n, Q, i: Q["Fr"] * n["damp"][0]))
  members["v2_damp_hi"] = member(mod(c=lambda n, Q, i: Q["c"] * n["damp"][1], Fr=lambda n, Q, i: Q["Fr"] * n["damp"][1]))
  members["v2_fric_lo"] = member(mod(Fc=lambda n, Q, i: Q["Fc"] * n["fric"][0], Fr=lambda n, Q, i: Q["Fr"] * n["fric"][0]))
  members["v2_fric_hi"] = member(mod(Fc=lambda n, Q, i: Q["Fc"] * n["fric"][1], Fr=lambda n, Q, i: Q["Fr"] * n["fric"][1]))
  members["v2_J_lo"] = member(mod(J=lambda n, Q, i: Q["J"] * n["J"][0]))
  members["v2_J_hi"] = member(mod(J=lambda n, Q, i: Q["J"] * n["J"][1]))
  members["v2_d_hi"] = member(mod(d=lambda n, Q, i: Q["d"] + n["d"][1]))
  members["v2_dip"] = member(lambda n, i: dict(n["dip"], d=0.0) if n["dip"] else dict(n["P"]))
  members["s_k_half"] = member(mod(k=lambda n, Q, i: 0.5 * n["k_lo"], ka=lambda n, Q, i: Q["ka"] * 0.5 * n["k_lo"] / Q["k"]))
  members["s_k_old"] = member(mod(k=lambda n, Q, i: OLD_NOMINAL_K[i], ka=lambda n, Q, i: Q["ka"] * OLD_NOMINAL_K[i] / Q["k"]))
  members["s_damp_half"] = member(mod(c=lambda n, Q, i: Q["c"] * n["damp"][0] * 0.5, Fr=lambda n, Q, i: Q["Fr"] * n["damp"][0] * 0.5))
  members["s_delay"] = member(mod(d=lambda n, Q, i: Q["d"] + n["d"][1] + 0.024))
  members["s_J_x3"] = member(mod(J=lambda n, Q, i: Q["J"] * n["J"][1] * 3))
  members["s_corner"] = member(mod(k=lambda n, Q, i: n["k_lo"], c=lambda n, Q, i: Q["c"] * n["damp"][0],
                                   Fr=lambda n, Q, i: Q["Fr"] * n["damp"][0], J=lambda n, Q, i: Q["J"] * n["J"][1],
                                   d=lambda n, Q, i: Q["d"] + n["d"][1]))
  for m in members:
    cls[m] = "stress" if m.startswith("s_") else "supported"
  dip_all = all(n["dip_ok"] for n in per_node[3:] if n["dip"])
  if not dip_all:
    cls["v2_dip"] = "stress"
  json.dump(dict(members=members, cls=cls, per_node=per_node, delay_extra=delay_hi,
                 dip_ok={n["band"]: n["dip_ok"] for n in per_node}), open(FROZEN, "w"), indent=1)
  print("family v2 frozen:", len(members), "members; dip class", cls["v2_dip"], "; delay range", delay_hi)


_F = _load(FROZEN)
NAMES = list(_F["members"]) if _F else []
CLASS = dict(_F["cls"]) if _F else {}
DELAY_EXTRA = float(_F["delay_extra"]) if _F else 0.0
PERF_SET = ["v2_nom", "v2_k_lo", "v2_k_hi", "v2_damp_lo", "v2_fric_hi", "v2_J_hi", "v2_d_hi", "v2_dip", "s_k_old",
            "s_damp_half", "s_corner"]


def delay_at(name, v):
  """Member input delay at speed v: the node value (nearest node at or below v; supported delay is per band)."""
  m = _F["members"][name]
  i = max([j for j, x in enumerate(P2.V_NODES) if x <= v] or [0])
  return float(m["d"][i])


def make(name, v=None):
  m = _F["members"][name]
  d = max(m["d"]) if v is None else delay_at(name, v)    # one input delay per plant; per speed when v is given
  p = P2.V2Params(name=name, delay_s=d, note=CLASS[name], **{k: tuple(m[k]) for k in P2.PNAMES})
  return P2.PlantV2(p)


if __name__ == "__main__" and len(sys.argv) > 1 and sys.argv[1] == "build":
  build()
