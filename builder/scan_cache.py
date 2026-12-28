"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Keeps the results of the slow, read-only scans within one process. A key holds the sha256 of every byte string the scan
read and all its other arguments, so changed bytes are always scanned again. One build uses each scan about once; the
tests, which build hundreds of images from the same stock image and cave, reuse them.
"""
from collections import OrderedDict

_KEPT = OrderedDict()
_LIMIT = 256


def cached(key, make):
  """make(), or the result it gave for this key before. Callers must not change what they get."""
  if key in _KEPT:
    _KEPT.move_to_end(key)
    return _KEPT[key]
  value = make()
  _KEPT[key] = value
  while len(_KEPT) > _LIMIT:
    _KEPT.popitem(last=False)
  return value
