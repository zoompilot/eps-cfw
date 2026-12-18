"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

WP8 proof suite: run a command that cannot hang the suite (revision 3.1; a multiprocessing.Pool whose worker died
waited for ever in the 2026-12-14 session). The command runs in its own session; when the time is up its whole
process group gets SIGTERM, then SIGKILL after KILL_GRACE_S, so pool workers and shell children go with it.

  run(argv, timeout, **popen_kw) -> (returncode, timed_out)     returncode is TIMEOUT_RC (124) on a timeout
  python3 run_to.py SECONDS CMD [ARG ...]                       the same from a shell (proof/run_s28.sh); exit 124

Heartbeat: a thread that writes one line a period (default 60 s, HEARTBEAT_S) naming what is running and for how
long, so a silent run can be told from a dead one.
"""
import os
import signal
import subprocess
import sys
import threading
import time

TIMEOUT_RC = 124
KILL_GRACE_S = 10
# Tooling (2026-12-15): a stopped suite leaves nothing running and writes nothing more. Every command started by
# run() / run_capture() is in LIVE while it runs; abort_all() (the SIGTERM / SIGINT handler that
# install_abort() sets) marks the process as aborting, kills every live process group and exits. A thread whose command
# was killed that way never returns to its caller, so no verdict or output is written from a killed run.
LIVE = set()
ABORTING = threading.Event()
_LIVE_LOCK = threading.Lock()


def _track(p, on):
  with _LIVE_LOCK:
    (LIVE.add if on else LIVE.discard)(p)
  if not on and ABORTING.is_set():
    threading.Event().wait()         # the process is being stopped: this result must not be used


def abort_all(signum=None, frame=None):
  ABORTING.set()
  with _LIVE_LOCK:
    live = list(LIVE)
  for sig in (signal.SIGTERM, signal.SIGKILL):
    for p in live:
      try:
        os.killpg(p.pid, sig)
      except (ProcessLookupError, PermissionError):
        pass
    if sig == signal.SIGTERM:
      t_end = time.time() + 3
      while time.time() < t_end and any(p.poll() is None for p in live):
        time.sleep(0.05)
  if signum is not None:
    sys.stderr.write(f"stopped by signal {signum}: {len(live)} running commands killed, nothing more written\n")
    sys.stderr.flush()
    os._exit(128 + signum)


def install_abort():
  for s in (signal.SIGTERM, signal.SIGINT):     # not SIGHUP: a run under nohup must outlive its terminal
    signal.signal(s, abort_all)


def _kill_group(p):
  for sig in (signal.SIGTERM, signal.SIGKILL):
    try:
      os.killpg(p.pid, sig)
    except (ProcessLookupError, PermissionError):
      pass
    try:
      p.wait(timeout=KILL_GRACE_S)
      return
    except subprocess.TimeoutExpired:
      continue


def run(argv, timeout, **kw):
  """subprocess.run(argv, **kw) with a deadline. Returns (returncode, timed_out). stdout / stderr as given in kw
  (file objects or None); capture is not offered: every caller writes to a log."""
  p = subprocess.Popen(argv, start_new_session=True, **kw)
  _track(p, True)
  try:
    return p.wait(timeout=timeout), False
  except subprocess.TimeoutExpired:
    _kill_group(p)
    return TIMEOUT_RC, True
  except BaseException:
    _kill_group(p)
    raise
  finally:
    _track(p, False)


def run_capture(argv, timeout, **kw):
  """As subprocess.run(argv, capture_output=True, text=True, **kw) with a deadline: (returncode, stdout, stderr,
  timed_out)."""
  p = subprocess.Popen(argv, start_new_session=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, **kw)
  _track(p, True)
  try:
    out, err = p.communicate(timeout=timeout)
    return p.returncode, out, err, False
  except subprocess.TimeoutExpired:
    _kill_group(p)
    out, err = p.communicate()
    return TIMEOUT_RC, out, err + f"\nFAILED(timeout): no result after {timeout} s\n", True
  except BaseException:
    _kill_group(p)
    raise
  finally:
    _track(p, False)


class Heartbeat:
  """Names of what is running, each with its start time; a daemon thread appends one line a period to `path`."""

  def __init__(self, path, period=None, extra=None):
    self.path, self.extra = path, extra
    self.period = float(period or os.environ.get("HEARTBEAT_S", "60"))
    self.running, self.done, self.total = {}, 0, 0
    self.lock = threading.Lock()
    self._stop = threading.Event()
    self._t = None

  def start(self):
    os.makedirs(os.path.dirname(self.path), exist_ok=True)
    self.write("heartbeat started")
    self._t = threading.Thread(target=self._loop, daemon=True)
    self._t.start()
    return self

  def stop(self):
    self._stop.set()
    self.write("heartbeat stopped")

  def begin(self, name):
    with self.lock:
      self.running[name] = time.time()

  def end(self, name):
    with self.lock:
      self.running.pop(name, None)
      self.done += 1

  def line(self):
    now = time.time()
    with self.lock:
      run = sorted(self.running.items(), key=lambda kv: kv[1])
      done, total = self.done, self.total
    parts = [f"{n} {now - t0:.0f} s" + (self.extra(n) if self.extra else "") for n, t0 in run]
    return f"done {done}" + (f"/{total}" if total else "") + "; running: " + (", ".join(parts) or "nothing")

  def write(self, s):
    with open(self.path, "a") as f:
      f.write(f"{time.strftime('%Y-%m-%d %H:%M:%S')} {s}\n")

  def _loop(self):
    while not self._stop.wait(self.period):
      try:
        self.write(self.line())
      except OSError:
        pass


def main():
  if len(sys.argv) < 3:
    sys.exit("usage: run_to.py SECONDS CMD [ARG ...]")
  rc, timed_out = run(sys.argv[2:], float(sys.argv[1]))
  if timed_out:
    print(f"FAILED(timeout): {' '.join(sys.argv[2:4])} ... no result after {sys.argv[1]} s", file=sys.stderr, flush=True)
  sys.exit(rc if rc >= 0 else 128 - rc)


if __name__ == "__main__":
  main()
