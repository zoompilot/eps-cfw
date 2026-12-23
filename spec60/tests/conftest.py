"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

V6's spec tests: python3 -m pytest tests, from spec60. V6 is switched on here, before anything imports consts, which reads the switch once per process.
The files linked to spec30 are helpers for these tests; as tests of their own they belong to V5.2 and run from spec30.
"""
import os
import sys

os.environ.setdefault("REV27", "1")
os.environ.setdefault("V6", "1")
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.dirname(HERE), HERE]
collect_ignore = [f for f in os.listdir(HERE) if f.startswith("test_") and not f.startswith("test_v6")]
