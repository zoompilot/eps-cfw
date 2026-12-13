import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(HERE))

# revision 2.7 TRIAL (control/rev27_trial_2026-12-10). One process tests one revision:
#   pytest tests            every module written for 2.6.4 or earlier, UNCHANGED, with consts.set_rev27(False) for the
#                           whole process (the 2.6.4 law, layout, block address and identity on the 2.7 code) and the
#                           2.6.4 goldens, which stay where they were (tests/golden). test_rev27 is not collected.
#   REV27=1 pytest tests    test_rev27 only: revision 2.7 and its goldens (tests/golden/rev27).
# The switch is thrown here, before any test module or scenarios.py is imported, because those build their scenario
# and parameter lists from consts at import. (At a merge into the canonical tree the convention is the other way
# round: 2.7 goldens at the top, 2.6.4's frozen in golden/rev264, older modules inside rev264compat.law264.)
import consts as _C  # noqa: E402
REV27 = bool(os.environ.get("REV27"))
REV_NOW = ("test_rev27.py", "test_neg_direct.py")   # revision 2.9: the direct mutant kills moved here from proof/
if not REV27:
  _C.set_rev27(False)
  collect_ignore = list(REV_NOW)
else:
  collect_ignore = [f for f in os.listdir(HERE) if f.startswith("test_") and f not in REV_NOW]


# revision 2.6.0: the 2.5.x revision tests assert 2.5.4's identity (CAL_VERSION 6, BUILD 0x0B) and replay
# their frozen goldens under the 2.5.4 loop law; run them inside rev254compat.law254 (test_rev26 checks 2.6 itself).
import pytest  # noqa: E402

LAW254_MODULES = {"test_rev25", "test_rev251", "test_rev252", "test_rev253", "test_rev254"}
LAW254_TESTS = {"test_cal_v6_layout", "test_build_id"}


@pytest.fixture(autouse=True)
def _law254_for_25x(request):
  name = request.node.originalname or request.node.name
  if request.module.__name__.rsplit(".", 1)[-1] in LAW254_MODULES and ("_reproduced_at_build_" in name
                                                                      or name in LAW254_TESTS):
    import rev254compat
    with rev254compat.law254():
      yield
  else:
    yield


# revision 2.6.1: tests that assert 2.6.0's identity (CAL_VERSION 7, the v7 block the owner confirmed r5 in) run inside
# rev260compat.law260; test_rev261 checks 2.6.1 itself. Owner 2026-12-08 (confirmed_cals DECISION_261): r5 is
# confirmed with kv 0 in the v8 block, so test_rev5_cals_confirmed_and_accepted checks 2.6.1 itself again
LAW260_TESTS = {("test_rev26", "test_ids")}


@pytest.fixture(autouse=True)
def _law260_for_260(request):
  name = request.node.originalname or request.node.name
  if (request.module.__name__.rsplit(".", 1)[-1], name) in LAW260_TESTS:
    import rev260compat
    with rev260compat.law260():
      yield
  else:
    yield


# revision 2.6.2: tests that assert 2.6.1's identity (STATE_USED 0x090, wop_f) or compare 2.6.1 with 2.6.0 run inside
# rev261compat.law261 (the IIR w_op filter, the 2.6.1 state layout and ffcap_le_auth without the kv term); test_rev262
# checks 2.6.2 itself
LAW261_TESTS = {("test_rev261", "test_ids"), ("test_rev261", "test_kv0_is_260_on_every_260_golden"),
                ("test_rev261", "test_kv0_is_260_on_random26"), ("test_rev261", "test_bounds_refused_by_validate")}


@pytest.fixture(autouse=True)
def _law261_for_261(request):
  name = request.node.originalname or request.node.name
  if (request.module.__name__.rsplit(".", 1)[-1], name) in LAW261_TESTS:
    import rev261compat
    with rev261compat.law261():
      yield
  else:
    yield


# revision 2.6.4: test_rev263 checks 2.6.3 itself (its goldens, the 2.6.3 rate limits and bounds, no slew monitor): the
# whole module runs inside rev263compat.law263; test_rev264 checks 2.6.4
LAW263_MODULES = {"test_rev263"}


@pytest.fixture(autouse=True)
def _law263_for_263(request):
  if request.module.__name__.rsplit(".", 1)[-1] in LAW263_MODULES:
    import rev263compat
    with rev263compat.law263():
      yield
  else:
    yield
