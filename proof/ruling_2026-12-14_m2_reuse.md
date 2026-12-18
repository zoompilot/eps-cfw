# Owner ruling 2026-12-14: reuse the 3.0 mutant verdicts across a test-file fix (one time)

Owner: "skip the 2.5 hours just this time if we have already run it."

The 217 mutant verdicts of the 2026-12-14 3.0 run (proof/out/neg_cache/*_k2_*, spec tree 8f73c58e2cea98badf2f82788a19905da49af90247e7c3a0a38f1bf18eac2318) were made
before spec30/tests/test_neg_direct.py was fixed: its gate still asked for the 2.9 build (0x11) so it skipped on 3.0,
its build folder was neg29_direct (now neg30_direct), and the keeps-sign direct test was added. That file is the only
difference between the tree the verdicts ran under and the current tree (68defbf8ca34d7f98adeec2717462daed4d08e648882da768077ce27db29f21b); this was checked
by rebuilding the pre-fix file and recomputing the tree hash. Harness, ladder (L1, L3, L4) and emulator
(c2bea8e3a47e9db0) are unchanged. The M2 ladder does not read test_neg_direct.py.

negcov.SPEC_TREE_REUSE maps exactly 68defbf8ca34d7f98adeec2717462daed4d08e648882da768077ce27db29f21b to 8f73c58e2cea98badf2f82788a19905da49af90247e7c3a0a38f1bf18eac2318. Any further change to spec30 misses the map, and M2 reruns everything as
before.

## Extension (owner "OK", 2026-12-14)

The same reuse covers listing neg_r30_stall_keeps_sign in spec30/negative_controls.py (EQUIVALENT_30, DIRECT_TESTS_30).
That file is read by evaluate.py only, not by the M2 ladder. The tree with the listing (69b9b7236fec5e226ba1bc351e439ddf22a3248c543d23788b5abc5813be37d9) differs from
68defbf8ca34d7f98adeec2717462daed4d08e648882da768077ce27db29f21b in that file only (checked the same way), and maps to 8f73c58e2cea98badf2f82788a19905da49af90247e7c3a0a38f1bf18eac2318 as well.
