<!--
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
-->

# Build, test and flash

> **An image you build yourself is a test image.** It is for the emulator, not for a car.
> A bad flash can leave you without power steering.

If you only want angle steering in your car, you don't need any of this. zoompilot's flasher does it on the device, see
[below](#how-it-gets-into-the-car).

## What you need

| What | Needed for | Notes |
|---|---|---|
| Your stock backup | Building, and most of the tests | 393216 bytes, sha256 `a7cb3861...6528c` ([in full](../README.md#which-eps)). Any other image is refused |
| sh-elf gcc 15.2.0 and binutils 2.45.1 | The firmware | Another version makes other bytes, and the build refuses them |
| [sh2a-eps-emu](https://github.com/zoompilot/sh2a-eps-emu) at commit `ead92b4` | The builder and the emulator tests | An emulator of the EPS's processor |
| Python 3 with pytest, pytest-xdist and numpy | Tests | The builder and the spec use the standard library only |
| RAM and data flash dumps of your EPS, a recorded drive | Starting the whole EPS in the emulator | Optional |

### The compiler

You build gcc and binutils from the GNU sources. Only the C compiler itself is needed, without libgcc and without a C
library. Replace `$P` with a folder of your own:

```
# in an empty folder next to the unpacked sources
../binutils-2.45.1/configure --target=sh-elf --prefix=$P --disable-nls --disable-werror --disable-gdb --disable-sim \
  --disable-gprofng --disable-gold --without-zstd --without-debuginfod --enable-deterministic-archives --with-system-zlib
make && make install

# in another empty folder, with $P/bin in your PATH
../gcc-15.2.0/configure --target=sh-elf --prefix=$P --enable-languages=c --without-headers --with-newlib \
  --with-cpu=m2a-nofpu --with-endian=big --disable-multilib --disable-nls --disable-shared --disable-threads \
  --disable-libssp --disable-libquadmath --disable-libgomp --disable-libatomic --disable-lto --without-zstd --with-system-zlib
make all-gcc && make install-gcc
```

gcc also wants GMP, MPFR and MPC. `contrib/download_prerequisites` in its source folder gets them.

### The emulator

```
git clone https://github.com/zoompilot/sh2a-eps-emu
git -C sh2a-eps-emu checkout ead92b4
```

### Paths

```
cp env.example.sh env.sh      # then fill in your paths, git ignores this file
make setup-check
```

`setup-check` says what is missing. The make commands read `env.sh` themselves.

| Variable | Points to |
|---|---|
| `EPS_STOCK_IMAGE` | Your stock backup |
| `SH_TC` | The folder you gave as `$P` |
| `SH2A_EMU` | The `sh2a_emu` folder inside the emulator |
| `EPS_STOCK_SRAM`, `EPS_STOCK_EEPROM`, `EPS_DRIVES_DIR` | Optional: dumps and recorded drives, for starting the whole EPS |
| `EPS_CAPSTONE_PY`, `EPS_LISTING`, `EPS_DATAREFS`, `EPS_FIX_CHECKSUMS` | Optional: second opinions for the builder. It says which checks it skips without them |

## Build

```
make cave     # compile our code
make image    # put it into your stock image
```

"Cave" is the usual word for code placed in the unused space of a firmware. `make cave` runs `firmware/build.sh`: it
writes a header from the spec, compiles, links the four regions, and checks the result. `make image` runs
`builder/build_image.py`: it takes your stock image, puts in the code, the calibration and the few changed bytes, seals
the checksums, and then checks the finished image from the outside.

You should get exactly this image (V6, BUILD `0x16`, CAL_ID `0x3FB6`):

```
59f571e2d2d318f991e5ac56a5ca1f1a32407a431219e69ab7037013b41945d7
```

It hasn't been in a car. If you get another sha256 without having changed anything, look at the compiler version first.

When something doesn't fit, the builder writes `REFUSED` with the number of the check and doesn't write an image. Beside
the image it writes a report and a list of every changed byte. The file name of a test image says
`TEST-ONLY-NOT-FOR-CAR`. The builder can also make an image for a car, but that needs proof files that aren't in this
repo.

## Test

| Command | What it does | Needs |
|---|---|---|
| `make test-spec` | The control law, on its own | Python |
| `make test-builder` | The builder has to accept the right image and refuse wrong ones | Backup, compiler, emulator |
| `make test-emulator` | The compiled code against the spec, tick by tick, also with damaged memory and messages | Backup, compiler, emulator |
| `make test-flash-driver` | The program that writes the flash: its bytes, and a run in a simulator | Python. The simulator: backup |
| `make test-boot` | Your image starts in the emulator with the whole EPS, and one with a wrong bit is refused | All of the above, dumps and a recorded drive |
| `make test` | All that your inputs allow. It says what it skips | |
| `make check-clean` | No file in the repo has 16 bytes in a row of the stock image | Backup |

## Patches

```
make patch
```

This writes the difference between the stock image and yours as a JSON file. It holds only bytes of ours, so you can
share it, and it carries the sha256 of the stock image and of the result.

To get an image back from a patch, and to check a patch without writing anything:

```
. ./env.sh
python3 tools/mk_patch.py apply "$EPS_STOCK_IMAGE" PATCH.json OUT.bin
python3 tools/mk_patch.py check "$EPS_STOCK_IMAGE" PATCH.json
```

Both refuse another stock image, a result with another sha256, and a patch that touches the boot block.

## How it gets into the car

On a comma device with zoompilot, there is an EPS page under Settings, Developer. It works over the car's CAN bus:

1. **Back up.** It reads the stock firmware from your EPS, which takes about ten minutes with the engine running and the
   car parked. Copy the backup off the device and keep it.
2. **Install.** It applies the patch to your own backup and writes the result, in about 90 seconds. Stay parked and keep
   the ignition on. There is no power steering while it writes.
3. **Restart the car.** Until then the dash shows faults.

The page only installs images that it knows by sha256. It doesn't take one that you built.

The EPS's boot block does the writing, with a small program that is loaded into RAM for it. That's `flash_driver/`. It
refuses to write below `0xC000`, so the boot block stays, and it reads back everything it has written. Its simulator is
a model from the chip's manual. It shows that the program does what we meant, but it isn't the real chip.

If the write is interrupted, the EPS stays in its boot block and there is no power steering. The page can then finish
the job.

## Back to stock

The same page has "restore stock". It writes your own backup and also takes about 90 seconds. A stock EPS answers with
the software ID `KSD5-3210X-C-00`, a patched one with `KSD5+3210X+D+00`.

Without your own backup there is no way back to stock with what is in this repo. If you buy a used EPS, look at its
software ID first. With a `+` in it, a backup you read from it is a patched firmware, not Mazda's.
