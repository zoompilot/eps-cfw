"""Revision 2.5 golden scenarios for the engage-seed routine with the main cave, closed loop through the stock state
machine model (lkas_model.py). Each: (function -> (inputs, records), calibration). Goldens: tests/golden/seed_*.json,
replayed open loop by lkas_model.replay.

Common shape: the cave steers at 20 km/h from tick ~40 (state 6, fade full), the car slows to a stop (the stock
drop-out 6 -> 3 at speed word 0), stands, and pulls away at 3.6 km/h/s (1 m/s^2); openpilot wants a new angle after
the stop (desired -15 deg from tick 600), so the first torque after the stop is visible.
"""
import lkas_model as L

PRE, DECEL = 200, 200
T25 = ["cal_target_r5", {"seed_n": 25}]      # the owner-confirmed target calibration with the 0.1 s engage wait
ACC = L.accel(3.6, 1000)       # km/h after 1000 ticks of 1 m/s^2


def stop_go(stop=200, after=600):
  return L.profile([(PRE, 20, 20), (DECEL, 20, 0), (stop, 0, 0), (1000, 0, ACC)]), PRE + DECEL + stop + after


def sc(cal, stop=200, after=600, **kw):
  prof, n = stop_go(stop, after)
  return lambda: L.run(cal, n, prof, **kw)


def flap():
  """Creep at 3 km/h; five dips to 0.2 km/h (word 0: the stock drop-out) 250 ticks apart, each 50 ticks down, 10 held,
  50 up. The cave steers before the first dip."""
  segs = [(PRE, 20, 20), (100, 20, 3)]
  for _ in range(5):
    segs += [(50, 3, 0.2), (10, 0.2, 0.2), (50, 0.2, 3), (140, 3, 3)]
  segs += [(300, 3, 3)]
  prof = L.profile(segs)
  n = sum(s[0] for s in segs)
  return prof, n


def sc_flap(cal):
  prof, n = flap()
  return lambda: L.run(cal, n, prof, desired01=lambda t: 50 if t < 250 else (-150 if (t // 250) % 2 else 150))


def word2_tick(stop):
  """First tick of the pull-away with the speed word >= 2 (for event placement)."""
  prof, n = stop_go(stop)
  return next(t for t in range(PRE + DECEL + stop, n) if L.speed_word(prof(t)) >= 2)


W2 = word2_tick(200)


def ev_window(t0, n, **kv):
  return lambda t: kv if t0 <= t < t0 + n else None


def sc_override():
  """6 -> 3 by the driver override (no stop): speed stays at 5 km/h; the routine must not seed (stock 3.0 s)."""
  prof = L.profile([(1400, 5, 5)])
  return lambda: L.run("cal_first_drive", 1400, prof, events=ev_window(300, 1, ovr=True))


def sc_ignition():
  """First engagement after ignition: state 3, fade idle, su not qualified, the main cave never called; the car
  pulls away. No seed ("main_magic", then no stop latch): the stock 750 ticks."""
  prof = L.profile([(100, 0, 0), (1000, 0, ACC)])
  return lambda: L.run("cal_first_drive", 1000, prof, lk0=3, fade0=(0, 0), su=False)


def _seed_n_byte():
  from scenarios import C
  return C.CAL_OFFSETS["seed_n"][0] + 1


SEED_SCENARIOS = {
  "stop_go_125": (sc("cal_first_drive"), "cal_first_drive"),
  "stop_go_25": (sc(T25), T25),
  "stop_go_off": (sc(["cal_first_drive", {"seed_n": 750}], after=1000), ["cal_first_drive", {"seed_n": 750}]),
  "long_stop": (sc("cal_first_drive", stop=2700, after=400), "cal_first_drive"),
  "override_exit": (sc_override(), "cal_first_drive"),
  "first_ignition": (sc_ignition(), "cal_first_drive"),
  "stock_frames": (sc("cal_first_drive", after=1000, torque_frames=True), "cal_first_drive"),
  "flap_125": (sc_flap("cal_first_drive"), "cal_first_drive"),
  "flap_25": (sc_flap(T25), T25),
  "f211": (sc(T25, events=ev_window(W2 + 10, 12, f211=(1, 0, 0))), T25),
  "speed_bad": (sc(T25, events=ev_window(W2, 40, speed_bad=1)), T25),
  "cal_corrupt": (sc(T25, after=1000, events=lambda t: {"cal_poke": [[_seed_n_byte(), 0x04]]}
                     if t == PRE + DECEL + 50 else None), T25),
  "stop_then_override": (sc(T25, after=1400, events=ev_window(W2 + 500, 1, ovr=True)), T25),
  "block_flip": (sc(T25, after=1000, events=lambda t: {"seed_poke": [[0x05, 0x02]]}
                    if t == PRE + DECEL + 100 else None), T25),
}
