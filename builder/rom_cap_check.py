"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
"""rom_cap_check.py : the builder's own check of the highest torque in the finished image's table (REVIEW 11.191, 11.192, 11.195). Raised variant only.
Written separately from limit_tables.py's checks and sharing no code with them, so that one catches the other.

  rom_cap_errors(image) -> list of texts, empty when both copies of the table keep both limits
  planted_cases(image)  -> [(name, image, must_refuse)]: the builder runs them on every raised build and stops if one is judged wrongly

The table: 9 speeds and 9 values, u16 big-endian. The application reads the copy at 0x5665A (speeds) / 0x5666C (values), the boot-side copy lies at 0x1D11A / 0x1D12C. Speeds in 0.5 km/h.
Between two speeds the application computes (0x36068 at start-up, 0x35D14 on every pass): slope = |y1 - y0| * 32768 / (x1 - x0), whole part; y = y0 + or - ((v - x0) * slope >> 15)."""
import struct

COPIES = ((0x5665A, 0x5666C), (0x1D11A, 0x1D12C))
LIMITS = ((110, 1213, "55 km/h"), (120, 1180, "60 km/h"))      # speed raw, most output units, name


def _table(image, at):
  return struct.unpack_from(">9H", image, at[0]), struct.unpack_from(">9H", image, at[1])


def _value(speeds, values, v):
  if v <= speeds[0]:
    return values[0]
  if v >= speeds[8]:
    return values[8]
  k = max(i for i in range(8) if speeds[i] <= v)
  dy, dx = values[k + 1] - values[k], speeds[k + 1] - speeds[k]
  part = ((v - speeds[k]) * ((abs(dy) << 15) // dx)) >> 15
  return values[k] + part if dy >= 0 else values[k] - part


def rom_cap_errors(image):
  out, seen = [], []
  for at in COPIES:
    x, y = _table(image, at)
    seen.append((x, y))
    if any(b <= a for a, b in zip(x, x[1:])):
      out.append(f"table at 0x{at[0]:X}: speeds not rising {x}")
      continue
    for v, most, name in LIMITS:
      got = _value(x, y, v)
      if got > most:
        out.append(f"table at 0x{at[1]:X}: {got} u at {name}, at most {most}")
  if seen[0] != seen[1]:
    out.append("the two copies of the table differ")
  return out


def _plant(image, copies, change):
  b = bytearray(image)
  for at in copies:
    x, y = _table(b, at)
    struct.pack_into(">9H", b, at[1], *change(x, list(y)))
  return bytes(b)


def planted_cases(image):
  """Needs speeds of its own at 50 and 60 km/h (raw 100, 120) in the table; another table raises, and the author has to look."""
  x, _ = _table(image, COPIES[0])
  i50, i60 = x.index(100), x.index(120)
  if i60 != i50 + 1:
    raise ValueError(f"a speed between 50 and 60 km/h in the table {x}: the planted rows for 55 km/h have to be written anew")

  def at60(n):
    return lambda _x, y: y[:i60] + [n] + y[i60 + 1:]

  def at50(n, n60):
    return lambda _x, y: y[:i50] + [n, n60] + y[i60 + 1:]
  return [("as built", bytes(image), False),
          ("60 km/h 1190, both copies", _plant(image, COPIES, at60(1190)), True),
          ("60 km/h 1181, both copies", _plant(image, COPIES, at60(1181)), True),
          ("60 km/h 1190, application's copy", _plant(image, COPIES[:1], at60(1190)), True),
          ("60 km/h 1190, boot-side copy", _plant(image, COPIES[1:], at60(1190)), True),
          ("55 km/h 1220 (50: 1260, 60: 1180), both copies", _plant(image, COPIES, at50(1260, 1180)), True),
          ("55 km/h 1214 (50: 1246, 60: 1180), both copies", _plant(image, COPIES, at50(1246, 1180)), True),
          ("at both limits, 1213 and 1180 (50: 1245), both copies", _plant(image, COPIES, at50(1245, 1180)), False)]


def check_or_stop(image):
  """The builder's call on the finished raised image: raises ValueError with every text; first shows that the check itself works."""
  for name, img, refuse in planted_cases(image)[1:]:
    if bool(rom_cap_errors(img)) != refuse:
      raise ValueError(f"rom_cap_check: the planted row '{name}' was {'let through' if refuse else 'refused'}")
  bad = rom_cap_errors(image)
  if bad:
    raise ValueError("highest torque of the table: " + "; ".join(bad))
