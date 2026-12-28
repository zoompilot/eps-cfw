# Copyright (c) 2026-, Zeph Leggett.
#
# This file is part of zoompilot and is licensed under the MIT License.
# See the LICENSE.md file in the root directory for more details.
#
# Every command of this repository in one place. Your paths go into env.sh (copy env.example.sh); $(ENV) reads them.

SHELL := /bin/bash
ENV := $(if $(wildcard env.sh),. ./env.sh;)

# worker processes for the tests: make test JOBS=8
JOBS ?= 4

CAVE := firmware/out/cave
IMAGE_DIR := out/image
# make image writes the path of the image it built into this file; older images stay in the folder
IMAGE := $(IMAGE_DIR)/latest.txt
PATCH := out/eps-cfw.patch.json
PUBLISHED := 59f571e2d2d318f991e5ac56a5ca1f1a32407a431219e69ab7037013b41945d7

# $(call need,NAME ...) stops with a plain message if one of these inputs is missing or wrong
need = @$(ENV) why=$$(python3 tools/setup_check.py $(1)) || { echo "$@ can't run: $$why"; exit 1; }
PYTEST := python3 -m pytest -q -rs -p no:cacheprovider

.PHONY: help
help:  ## list the commands
	@grep -hE '^[a-z-]+:.*## ' Makefile | awk -F ':.*## ' '{ printf "  make %-18s %s\n", $$1, $$2 }'

.PHONY: setup-check
setup-check:  ## which of the inputs in env.sh are there and right
	@$(ENV) python3 tools/setup_check.py

# ---- build

.PHONY: cave image patch
cave:  ## compile our code (firmware/out/cave)
	$(call need,compiler)
	$(ENV) firmware/build.sh cave $(CAVE)

# Needed until the builder has these as its defaults; then remove them.
IMAGE_ARGS := $(shell grep -q '"--v6"' builder/build_image.py && echo "--v6 --cave-dir $(CAVE) --cal R-S1 --letter D")

image: cave  ## put it into your stock image and compare the result with the published one (out/image)
	$(call need,image compiler emulator)
	@mkdir -p $(IMAGE_DIR)
	$(ENV) python3 builder/build_image.py --test $(IMAGE_ARGS) --out $(IMAGE_DIR) > $(IMAGE_DIR)/log.txt 2>&1 || { tail -n 20 $(IMAGE_DIR)/log.txt; exit 1; }
	@set -- $$(grep '^wrote .* sha256 ' $(IMAGE_DIR)/log.txt); echo "$(IMAGE_DIR)/$$(basename "$$2")" | tee $(IMAGE); \
	if [ "$$4" = $(PUBLISHED) ]; then echo "sha256 $$4: same as published"; \
	else echo "sha256 $$4: DIFFERENT from the published $(PUBLISHED)"; echo "Expected if you changed the code. If not, run make setup-check."; fi

patch: image  ## write that image as a patch without stock bytes (out/eps-cfw.patch.json)
	$(ENV) python3 tools/mk_patch.py make "$$EPS_STOCK_IMAGE" "$$(cat $(IMAGE))" $(PATCH)

# ---- test

.PHONY: test test-spec test-builder test-emulator test-flash-driver test-boot check-clean
test:  ## all tests that can run with your inputs; says which it skips and why
	@$(ENV) run() { t=$$1; shift; echo "== $$t"; \
	  if why=$$(python3 tools/setup_check.py $$*); then $(MAKE) --no-print-directory $$t || failed="$$failed $$t"; \
	  else echo "skipped: $$why"; skipped="$$skipped $$t"; fi; }; \
	run test-spec python; run test-flash-driver python; run test-builder python image compiler emulator; \
	run test-emulator python image compiler emulator; run test-boot python image compiler emulator dumps; run check-clean image; \
	echo "=="; [ -z "$$skipped" ] || echo "skipped:$$skipped"; [ -z "$$failed" ] || { echo "FAILED:$$failed"; exit 1; }; echo "the others passed"

test-spec:  ## the control law, needs only Python
	$(ENV) $(PYTEST) -n $(JOBS) spec/tests

test-builder: cave  ## the builder has to accept the right image and refuse wrong ones
	$(call need,python image compiler emulator)
	$(ENV) $(PYTEST) -n $(JOBS) builder

test-emulator: cave  ## the compiled code against the spec, call by call, in the emulator
	$(call need,python image compiler emulator)
	@$(MAKE) --no-print-directory -j$(JOBS) emu-ticks-1 emu-ticks-11 emu-ticks-21 emu-output emu-engage emu-arithmetic

.PHONY: emu-output emu-engage emu-arithmetic
emu-ticks-%:
	@$(ENV) python3 emulator/compare_ticks.py $(CAVE) $* 10 3000
emu-output:
	@$(ENV) python3 emulator/compare_output_check.py $(CAVE)
emu-engage:
	@$(ENV) python3 emulator/compare_engage_seed.py $(CAVE)
emu-arithmetic:
	@$(ENV) python3 emulator/compare_arithmetic.py $(CAVE)

test-flash-driver:  ## the program that writes the flash: its assembler, its bytes, and a run in a simulator
	$(ENV) $(PYTEST) flash_driver
	@$(ENV) if why=$$(python3 tools/setup_check.py image); then python3 flash_driver/sim_driver.py; else echo "skipped the simulator: $$why"; fi

test-boot: image  ## start the whole EPS in the emulator with your image (needs dumps and a recorded drive)
	$(call need,python dumps)
	@$(MAKE) --no-print-directory -j$(JOBS) boot-check boot-limit

.PHONY: boot-check boot-limit
boot-check:
	@$(ENV) python3 emulator/boot_check.py "$$(cat $(IMAGE))"
boot-limit:
	@$(ENV) python3 emulator/rom_fullscale.py "$$(cat $(IMAGE))"

check-clean:  ## no tracked file may hold 16 bytes in a row of the stock image
	$(call need,image)
	$(ENV) python3 tools/check_clean.py "$$EPS_STOCK_IMAGE"
