#!/usr/bin/env python3
"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Builds the EPS image: your stock image, plus our compiled code ("the cave"), plus a calibration, with new checksums.

  python3 builder/build_image.py                 a test image of the release calibration, in builder/out
  python3 builder/build_image.py --checklist     what a car build needs

The build runs in eight steps. Each step makes numbered checks (1.1, 4.34b, ...), about 164 in all. The first one that fails
stops the build, and nothing is written. A check whose optional input is missing is skipped on a test build and stops a car
build.

  step                                                           module
  1, 2  the spec, the stock image, the bytes at every site       inputs_and_sites.py
  3     what the stock image refers to                           references.py, region_checks.py
  4     the compiled code: files, code paths, second tools       cave_files.py, cave_code.py, cave_tools.py
  5     the calibration                                          calibration_checks.py
  6     write the bytes, compute the checksums                   write_and_seal.py, seals.py
  7     the finished image                                       output_checks.py, region_checks.py, limit_tables.py,
                                                                 image_values.py, rom_cap_check.py
  8     the car gate, the register, the files                    car_gate.py, release_list.py, image_register.py, reports.py

A test image (the default) has TEST-ONLY-NOT-FOR-CAR in its name and in every report. --for-car builds the same bytes, but
only for the two images listed in release_list.py, each with its own proof stamp and owner decision.

Inputs that are not in this repository come from the environment (env.example.sh) or from options:

  EPS_STOCK_IMAGE     your own backup of the stock image, checked by sha256       required
  SH_TC               where the sh-elf binutils are installed                     required
  EPS_LISTING         your own disassembly listing of the stock image             optional
  EPS_DATAREFS        your own table of its data references                       optional
  EPS_FIX_CHECKSUMS   a separately written checksum tool                          optional
  EPS_CAPSTONE_PY     a Python with capstone, for a second disassembler           optional

Exit code: 0 built, 2 refused, 3 refused because of an internal error.
"""
import argparse
import os
import sys

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
# emulator/boot_check.py uses S, CR, sum16 and verify_seals through this module.
import image_register  # noqa: E402
import limit_tables as LT  # noqa: E402
import release_list  # noqa: E402
import sh2a_scan as S  # noqa: E402, F401
from calibration_checks import CalibrationChecks  # noqa: E402
from car_gate import OWNER_FORMAT, STAMP_FORMAT, CarGate  # noqa: E402
from cave_code import CaveCode  # noqa: E402
from cave_files import CaveFiles  # noqa: E402
from cave_tools import CaveTools  # noqa: E402
from check_log import BuildError, CheckLog  # noqa: E402
from inputs_and_sites import InputsAndSites  # noqa: E402
from output_checks import OutputChecks  # noqa: E402
from references import References  # noqa: E402
from reports import Reports  # noqa: E402
from seals import sum16, verify_seals  # noqa: E402, F401
from stock_image import CR  # noqa: E402, F401
from write_and_seal import WriteAndSeal  # noqa: E402

DEF_STOCK = os.environ.get("EPS_STOCK_IMAGE", "")


class Build(InputsAndSites, References, CaveFiles, CaveCode, CaveTools, CalibrationChecks, WriteAndSeal, OutputChecks,
            CarGate, Reports, CheckLog):
  """One build. Each base class holds the checks of one step. They share the results on self: a step may use what the steps
  before it have set (self.stock, self.r2, self.cal_blob, ...)."""

  def step4_cave(self):
    self.log("step 4: the compiled code")
    self.cave_region1()
    self.cave_region2()
    self.cave_region3()
    self.cave_region4()
    self.cave_tail()
    self.cave_provenance()
    self.cave_static_checks()
    self.cave_tool_checks()

  def run(self):
    self.load_spec()
    self.step1_stock()
    self.step2_sites()
    self.step3_refs()
    self.step4_cave()
    self.step5_cal()
    self.step6_write()
    self.step7_post()
    return self.emit()


LISTED = " and ".join(h[:8] for h in release_list.LISTS)
CHECKLIST = f"""What a car build needs (--for-car). It is refused if anything is missing.

Only the images listed in release_list.py ({LISTED}) can be built for a car, each with its own proof stamp and
owner decision. Every other image is refused.

E.1   The calibration passes consts.car_refusals. consts.serialise_cal(for_car=True) makes the car's block (check 5.2).
E.1b  spec/confirmed_cals.py holds the calibration by name, and every value equals the confirmed one, in the calibration and
      in the bytes of the block (check 5.9).
E.1c  The spec allows the image in a car: consts.v6_for_car and consts.v6_over_ok.
E.2   A proof stamp (--proof-stamp FILE, JSON):
        format               "{STAMP_FORMAT}"
        cave_bin_sha256, cave_elf_sha256             the compiled code
        build_id, cal_version, layout_version, spec_dir, confirmed_cals_sha256                     the spec
        consts_sha256        the sha256 that stands for the spec (spec_hash.py)
        cal_name, cal_id, cal_block_sha256           the calibration
        image_sha256         the image that was tested. A test build and a car build of one calibration have the same bytes
        release_list         the image's rows, as listed in release_list.py
E.3   An owner decision (--owner-decision FILE, JSON): format "{OWNER_FORMAT}", image_sha256,
      cal_name, cal_id, decision "approved", owner, date.
E.4   Every check of steps 1 to 7 passes on the car build itself, none skipped.

A car build is an image tested on the emulator, with the limits its list states. The builder never calls an image safe.
"""


def parse_args(argv=None):
  env = os.environ.get
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument("--checklist", action="store_true", help="print what a car build needs, and exit")
  kind = ap.add_mutually_exclusive_group()
  kind.add_argument("--test", action="store_true", help="build a test image (the default)")
  kind.add_argument("--for-car", action="store_true", help="build an image for a car, see --checklist")
  ap.add_argument("--cal", default="R-S1", help="calibration, one of consts.V6_CALS (default: %(default)s, the release)")
  ap.add_argument("--letter", default="D", choices=(LT.LETTER_STOCK, *LT.LETTERS_OWN),
                  help="letter of the part number KSD5+3210X+?+00 (default: %(default)s; stock's is C)")
  ap.add_argument("--cave-dir", default=os.path.join(ROOT, "firmware", "out", "cave"),
                  help="the compiled code (default: firmware/out/cave)")
  ap.add_argument("--out", default=os.path.join(HERE, "out"),
                  help="folder for the image and its reports (default: builder/out)")
  ap.add_argument("--stock", default=DEF_STOCK, help="stock image (default: EPS_STOCK_IMAGE)")
  ap.add_argument("--spec", default=env("EPS_SPEC_DIR") or os.path.join(ROOT, "spec"),
                  help="spec folder (default: EPS_SPEC_DIR, else spec)")
  ap.add_argument("--toolchain", default=env("SH_TC", ""), help="sh-elf binutils (default: SH_TC)")
  for name, variable in (("--listing", "EPS_LISTING"), ("--datarefs", "EPS_DATAREFS"),
                         ("--fix-checksums", "EPS_FIX_CHECKSUMS"),
                         ("--capstone-python", "EPS_CAPSTONE_PY")):
    ap.add_argument(name, default=env(variable, ""), help=f"optional input (default: {variable})")
  for n in ("", "2", "3"):
    ap.add_argument(f"--cave{n}-sha256", help=f"refuse any other cave{n}.bin")
  ap.add_argument("--image-register", default=env("V6_IMAGE_REGISTER") or image_register.REGISTER,
                  help="register of all images built (default: V6_IMAGE_REGISTER, else builder/image_register.jsonl)")
  ap.add_argument("--mutant", default="", metavar="WHY",
                  help="the image is broken on purpose, for a test; never with --for-car")
  ap.add_argument("--proof-stamp", help="car build: the proof stamp")
  ap.add_argument("--owner-decision", help="car build: the owner decision")
  a = ap.parse_args(argv)
  if a.mutant and a.for_car:
    ap.error("--mutant is an image broken on purpose, never for a car")
  if not a.checklist:
    if not a.stock:
      ap.error("set EPS_STOCK_IMAGE (or --stock) to your own backup of the stock image")
    if not a.toolchain:
      ap.error("set SH_TC (or --toolchain) to the folder the sh-elf binutils are installed in")
    if not os.path.isdir(a.cave_dir):
      ap.error(f"no compiled code in {a.cave_dir}: run firmware/build.sh first")
  for tool in ("toolchain", "capstone_python"):               # the tools run in a folder of their own
    path = getattr(a, tool)
    setattr(a, tool, os.path.abspath(path) if os.sep in path else path)
  return a


def run(argv=None, log=print):
  a = parse_args(argv)
  if a.checklist or a.for_car:
    log(CHECKLIST)
  if a.checklist:
    return None
  b = Build(a, log)
  stem, image_sha = b.run()
  log(f"wrote {stem}.bin sha256 {image_sha} ({'car build' if a.for_car else 'TEST IMAGE, NOT FOR A CAR'})")
  return b


def main():
  try:
    run()
  except BuildError as e:
    print(f"REFUSED: {e}", file=sys.stderr)
    sys.exit(2)
  except Exception as e:  # noqa: BLE001  an internal error refuses the build too
    import traceback
    traceback.print_exc()
    print(f"REFUSED (internal error): {e!r}", file=sys.stderr)
    sys.exit(3)


if __name__ == "__main__":
  main()
