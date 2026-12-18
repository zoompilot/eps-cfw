# Owner ruling 2026-12-14: 8.5 stack depth under timing stress, 16-byte allowance for 3.0

Owner: "yes, if it's safe and does not affect stock".

Finding: the 3.0 cave's stack depth D is 376 bytes (2.9: 372; the predictive-release helper stall_closing). Under
timing stress, the deepest stack point of the 3.0 image is 4 bytes below stock at level 154 (0xfff8bc60 vs
0xfff8bc64) and 8 bytes below at level 215 (0xfff8bc4c vs 0xfff8bc54). At levels 100, 205 and 220 it is not below
stock. 2.9 equalled stock at every level.

Rule for 3.0 (evaluate.py, the 8.5 per-level check sp_not_deeper_than_stock): test sp_min >= stock sp_min - 16
(SEED_DISP, the same allowance 8.9 L3 grants), and above 0xFFF8B138 as before. 2.9 and older keep the strict rule.

Why it is safe: the margin to 0xFFF8B138 stays about 2.8 KB (0xfff8bc4c - 0xFFF8B138 = 2836 B). At every level the
stop reason, watchdog, LK state order and fault values equal stock's. Stock is untouched: 8.1 (stock identity) passes.
