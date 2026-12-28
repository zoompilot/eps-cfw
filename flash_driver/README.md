# Flash driver

Copyright (c) 2026-, Zeph Leggett. Part of zoompilot, MIT License (see LICENSE.md in the root directory).

The chip (Renesas SH72A0) cannot run code from its flash while it erases or writes that flash. So the tester first loads a small program
into RAM, and the stock boot loader calls it for each erase and write. This folder is that program: `flashdrv.s`, assembled to 0x800 bytes
that load at 0xFFF80000. The zoompilot installer sends the `flashdrv` and `flashdrv_guard` builds and accepts a driver only by its sha256.

## How the boot loader calls it

The header is `01 00 50 22`, then four entry addresses. Every entry gets the address of a parameter block in r4 (0xFFF80D94: +4 error code,
+8 address, +0xC length, +0x10 data, +0x14 watchdog callback) and returns an error code, 0 for success, in r0 and at +4.

| tester sends | entry | what it does |
|---|---|---|
| `31 01 03 01` | init (+4) | checks itself, the callback, the clock and the timer, then enters and leaves flash programming mode once |
| `31 01 FF 00` | erase (+0xC) | erases one whole block per call and reads it back as all 0xFF |
| `36` | write (+0x10) | writes one 0x100 byte page per call and reads it back; refuses a page that is not blank |
| `10 02` | deinit (+8) | leaves programming mode; the boot loader then zeroes the driver |

It refuses every address outside 0xC000-0x5FFFF, and a second check with its own constants refuses everything outside 0x8000-0x5FFFF. The
boot block (0x0-0x7FFF) is never addressed, and the boot loader sets its "Writ" marker in data flash (0x6008) before the first erase. After a
power cut the unit therefore starts in the boot loader and can be flashed again. All checks come before the first flash command.

The flash unit has to be told its clock. The boot loader runs it at 10 MHz (PBAN 10); the application and the stock calibration kernel run at
40 MHz, so their value is wrong here. Init refuses to work if the clock divider is not the boot loader's. Every wait is timed by CMT1, has a
second limit on its loop count, and calls the boot loader's watchdog callback.

## RAM while programming

The driver writes only its own block, its stack frame, the error code and the flash unit's registers.

| range | use |
|---|---|
| 0xFFF80000-0xFFF807FF | this driver |
| 0xFFF80800-0xFFF80D06 | boot loader: CAN, diagnostic buffer (page data from 0xFFF8087C), flags |
| 0xFFF80D8C-0xFFF80DEC | boot loader: parameter block (0x18 bytes from 0xFFF80D94), state |
| 0xFFF80DF0-0xFFF80FFB | boot loader: watchdog callback and the code it calls |
| 0xFFF81000-0xFFF81027 | boot loader: security and start-up state |
| up to 0xFFF8C000 | stack; the driver uses about 0x40 bytes |

## Error codes

The boot loader does not pass the code on: the tester sees NRC 0x22 (init) or 0x72 (erase, write).

| code | meaning | flash after it |
|---|---|---|
| 0x1001-0x1006 | own checksum, callback, watchdog pointer, callback code, clock, timer wrong | unchanged |
| 0x1007 | device name is another one (`flashdrv_diag_pim` builds) | unchanged |
| 0x2001-0x2004 | outside the hard range, outside the allowed range, not one whole block or page, data not in RAM | unchanged |
| 0x3001, 0x3002, 0x3003, 0x31xx | flash unit busy, programming mode refused, clock not accepted (xx: FSTATR0) | unchanged |
| 0x3004 | erase or write did not finish; the flash unit was reset | block or page half done |
| 0x3005-0x3008 | programming mode could not be left cleanly | as before |
| 0x3009 | the flash unit's own firmware is damaged; every later call is refused until a power cycle | as before |
| 0x4001 | page to write is not blank | unchanged |
| 0x4002, 0x4003 | page or block reads back wrong | wrong |
| 0x8xxx | the flash unit reported an error; 0x91A0 is a locked block | locked: unchanged |

## Build and check

`make test-flash-driver` runs all of this. Nothing but the simulation and the comparisons with the stock code needs private inputs.

- `build.py` assembles `flashdrv.s` with our own assembler (`sh2asm.py`) into eleven variants and writes `SHA256SUMS`: `flashdrv` (the one that
  flashes), `flashdrv_guard` (init also erases block 0x50000, no write), and nine that only run some of init's checks to find out which fails.
- `selfcheck.py` disassembles a built driver and checks its entries, branches and constants, and that no flash address below 0xC000 is built in.
- `sim_driver.py` runs the driver against a model of the flash unit: normal use, refused requests, timeouts, errors and exceptions.
- `test_sh2asm.py` checks the assembler and compares the builds with `SHA256SUMS`.

## Open risks

- The model of the flash unit in `sim_driver.py` is our own reading of the hardware manual. It shows that the driver does what we meant, not
  that the chip agrees. This repository has no record of the error paths on a real unit.
- Exceptions (NMI and others) and the flash unit's firmware errors (0x3009) have been tested only in that model. How the NMI pin is wired on the
  board is unknown. Divide exceptions (vectors 17 and 18) are not covered; neither the driver nor the callback contains a divide.
- Lock bits are not cleared, on purpose. A locked block is refused with 0x91A0 and stays as it was, and this driver then cannot flash it.
- If the flash unit times out and the clock message after its reset fails as well, it has no clock setting until a power cycle. The tester cannot
  see which error it was, so it has to ask for a power cycle after any driver error.
- The timeouts assume that CMT1 counts at 1.25 MHz. Init checks its setting and that it counts, not its rate. If it ran faster, an erase could
  be cut short: 0x3004, with the unit still in the boot loader.
- The 10 MHz crystal is worked out from the stock clock and CAN settings, not measured. With another one, PBAN 10 would be wrong.
- The meaning of the status bits in the idle check (mask 0xFB83) is from the manual. If it is wrong, init refuses with 0x3001; nothing is damaged.
- The manual gives no minimum for the reset of the flash unit (tRESW2). The driver holds it for 200 us; the stock kernel holds it about 20 us.
- "Writ" is set only by an erase request. A tester that writes a blank page without an erase request before it, in the same session, has no
  protection against a power cut. The tester has to send the erase first.
- Erase requests have to cover whole blocks from a block boundary, or the last call is refused.
- `flashdrv` fills its 0x800 bytes exactly. Anything added has to replace something.
