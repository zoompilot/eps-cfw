#!/usr/bin/env python3
"""Regenerate the golden vectors in tests/golden/ from the spec: python3 -I tests/gen_golden.py

Golden vectors are regression vectors of this spec, for the firmware (WP6/WP8 emulator replay) and the panda/DBC
side. logged_243.json is not generated: it holds 24 logged 0x243 payloads (openpilot and camera) whose checksums the
firmware accepted.
"""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import scenarios as S  # noqa: E402
import lkas_model as L  # noqa: E402
import seed_scenarios as SS  # noqa: E402
from scenarios import A, C  # noqa: E402

GOLD = os.path.join(HERE, "golden", "rev27") if C.REV27_LAW else os.path.join(HERE, "golden")   # 2.7 TRIAL: see conftest.py


def frame_vectors():
  rows = []

  def add(name, data, note):
    f = A.parse_243(data)
    p8 = f["p8"]
    t = ((p8 & 3) << 12) | f["pa"]
    t = t - 0x4000 if t & 0x2000 else t
    rows.append({"name": name, "hex": data.hex(), "note": note, "req": f["req"], "p8": p8, "pa": f["pa"],
                 "marker": p8 >> 8, "mode": (p8 >> 6) & 3, "reserved": (p8 >> 2) & 0xF, "target_01deg": t,
                 "pc": f["pc"], "p13": f["p13"], "checksum_ok": A.frame_checksum(data) == data[7]})

  add("standby_zero", A.angle_frame(1, C.MODE_STANDBY, 0), "STANDBY, target 0.0 deg")
  add("drive_pos", A.angle_frame(2, C.MODE_DRIVE, 123), "DRIVE, +12.3 deg (0x082 sign: left positive)")
  add("drive_neg", A.angle_frame(3, C.MODE_DRIVE, -456), "DRIVE, -45.6 deg")
  add("drive_max", A.angle_frame(4, C.MODE_DRIVE, C.TARGET_MAX), "DRIVE, +819.1 deg (clamped by the EPS)")
  add("drive_min", A.angle_frame(5, C.MODE_DRIVE, C.TARGET_MIN), "DRIVE, -819.2 deg (clamped by the EPS)")
  add("drive_ctr15", A.angle_frame(15, C.MODE_DRIVE, -1), "DRIVE, -0.1 deg, counter 15")
  add("err_mode0", A.angle_frame(6, 0, 0), "protocol error: mode 0")
  add("err_mode3", A.angle_frame(7, 3, 0), "protocol error: mode 3")
  add("err_reserved", A.angle_frame(8, C.MODE_DRIVE, 0, reserved=1), "protocol error: reserved != 0")
  add("err_angle_enabled", A.angle_frame(9, C.MODE_DRIVE, 0, pc=1), "protocol error: ANGLE_ENABLED set")
  add("stock_marker_req", A.angle_frame(10, C.MODE_DRIVE, 0, req=0x801), "marker but req != 0x800: torque frame")
  add("today_torque", A.torque_frame(11, 0x9A0), "today's openpilot torque frame (marker 0x8)")
  add("p13_set", A.build_243(12, 0x800, p8=0x580, pa=0x010, p13=1), "DRIVE +1.6 deg with byte6 bit3 set")
  add("bad_checksum", A.angle_frame(13, C.MODE_DRIVE, 10, chk=0x00), "DRIVE with a wrong checksum: ignored")
  return rows


def sign_example():
  """Signed worked example: wheel at 0x082 = 0.0, target +5.0 deg (0x082 sign), cal HOT so the numbers are visible."""
  ref = S.make_ref(cal_overrides=S.HOT_CAL)
  inp = dict(A.default_inputs(), speed_raw=20)
  ctr = 0
  rows = []
  for t in range(50):
    ctr = (ctr + 1) & 0xF
    mode = C.MODE_STANDBY if t < 30 else C.MODE_DRIVE
    i = dict(inp, frame=A.angle_frame(ctr, mode, 0 if t < 30 else 50))
    o = ref.tick(i)
    if t >= 30:
      rows.append({"tick": t, "frame_hex": i["frame"].hex(), "target_01deg_082_sign": 50, "theta16_int": 0,
                   "slot_native": o["slot"]})
  return {"meaning": ("Target +5.0 deg in 0x082 sign with the wheel at 0: internal error e = +800 A (op sign), "
                      "loop output D > 0 (op sign), slot = -D * 1024/G < 0 (native sign). lkas_output then gives "
                      "0xFFF85038 < 0, so 0x241 LKAS_EFFECTIVE = -0.7217 x 0xFFF85038 > 0, motor angle 0xFFF8434C "
                      "falls and 0x082 / 0x086 / 0xFFF8A15E rise toward the target."),
          "rows": rows}


def main():
  os.makedirs(GOLD, exist_ok=True)
  with open(os.path.join(GOLD, "frames_m1.json"), "w") as fh:
    json.dump(frame_vectors(), fh, indent=1)
  with open(os.path.join(GOLD, "sign_example.json"), "w") as fh:
    json.dump(sign_example(), fh, indent=1)
  only = sys.argv[1] if len(sys.argv) > 1 else None      # 2.7 TRIAL: gen_golden.py PREFIX regenerates ticks_PREFIX* only
  for name, (fn, fill, cal) in S.SCENARIOS.items():
    if only and not name.startswith(only):
      continue
    inputs = fn()
    ref = S.make_ref(cal_overrides=cal, fill=fill)
    res = S.replay(ref, inputs)
    doc = {"scenario": name, "init_fill": fill.hex() if fill else None, "cal_overrides": cal,
           "inputs": S.enc_inputs(inputs), "expect": res}
    with open(os.path.join(GOLD, f"ticks_{name}.json"), "w") as fh:
      json.dump(doc, fh, indent=None, separators=(",", ":"))
    reasons = sorted({C.REASON_NAMES[r["reason"]] for r in res if "reason" in r})
    print(f"{name}: {len(res)} ticks, reasons {reasons}")
  for name, (fn, cal) in ([] if only else SS.SEED_SCENARIOS.items()):
    inputs, _ = fn()
    res = L.replay(cal, inputs)
    doc = {"scenario": name, "cal": cal, "inputs": L.enc(inputs), "expect": res}
    with open(os.path.join(GOLD, f"seed_{name}.json"), "w") as fh:
      json.dump(doc, fh, indent=None, separators=(",", ":"))
    seeds = [i for i, r in enumerate(res) if r["wrote"] is not None]
    print(f"seed {name}: {len(res)} ticks, seeds at {seeds}")


if __name__ == "__main__":
  main()
