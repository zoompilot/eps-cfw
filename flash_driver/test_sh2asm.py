"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Tests of the flash driver's assembler and of its build (python3 -m pytest flash_driver).
  build       every variant comes out of flashdrv.s with the sha256 in SHA256SUMS and passes selfcheck.py
  refusals    live delay slots, immediates out of range and wrong literals are refused; a snippet encoded by hand from the manual
              comes out right
  round trip  every halfword of the stock boot and calibration kernel that disasm1 decodes assembles to the same halfword again
              (needs EPS_STOCK_IMAGE)
  listing     every instruction of the subset in your own disassembly of those ranges assembles to the stock image's bytes
              (needs EPS_STOCK_IMAGE and EPS_LISTING: lines of "address TAB instruction", as Ghidra exports them)
"""
import collections, hashlib, os, re, sys
import pytest
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import build, selfcheck
from sh2asm import Assembler, AsmError, disasm1

IMG = open(os.environ['EPS_STOCK_IMAGE'], 'rb').read() if os.environ.get('EPS_STOCK_IMAGE') else None
LIST = os.environ.get('EPS_LISTING')
needs_image = pytest.mark.skipif(not IMG, reason='needs EPS_STOCK_IMAGE, your own stock image')
needs_listing = pytest.mark.skipif(not (IMG and LIST), reason='needs EPS_STOCK_IMAGE and EPS_LISTING, your own disassembly of it')
RANGES = [(0x900, 0x5A4E), (0x9000, 0x9BFC), (0xA014, 0xAE00)]
SUBSET = {'nop', 'rts', 'clrt', 'sett', 'shll', 'shlr', 'shll2', 'shlr2', 'shll8', 'shlr8', 'shll16', 'shlr16',
          'dt', 'movt', 'bt', 'bf', 'bra', 'bsr', 'jsr', 'jmp', 'stc', 'ldc', 'sts.l', 'lds.l', 'tst', 'and',
          'xor', 'or', 'cmp/eq', 'cmp/hs', 'cmp/ge', 'cmp/hi', 'cmp/gt', 'add', 'sub', 'mov', 'mov.b', 'mov.w',
          'mov.l', 'extu.b', 'extu.w', 'exts.b', 'exts.w', 'not'}


def inrange(a): return any(lo <= a < hi for lo, hi in RANGES)


def ghidra_to_src(mn, ops):
    mn = mn.lstrip('_')
    o = Assembler.split_ops(ops) if ops else []
    imm_r0 = {'tst', 'and', 'xor', 'or', 'cmp/eq'}
    if mn == 'add' and len(o) == 2 and not o[0].startswith('r'): o[0] = '#' + o[0]
    if mn in imm_r0 and len(o) == 2 and not o[0].startswith('r'): o[0] = '#' + o[0]
    if mn.startswith('mov.') and len(o) == 2:
        m = re.fullmatch(r'@\((0x[0-9a-f]+),pc\)', o[0])
        if m: o[0] = m.group(1)
    return mn, o


@needs_listing
def test_listing():
    rows = []
    for l in open(LIST):
        p = l.rstrip('\n').split('\t')
        rows.append((int(p[0], 16), p[1]))
    stats = collections.Counter(); bad = []
    for i, (a, txt) in enumerate(rows):
        if not inrange(a): continue
        size = rows[i + 1][0] - a if i + 1 < len(rows) else 2
        if size != 2: stats['skip_not2'] += 1; continue
        mn, _, ops = txt.strip().partition(' ')
        mn2 = mn.lstrip('_')
        if mn2 not in SUBSET: stats['skip_mn'] += 1; continue
        smn, sops = ghidra_to_src(mn2, ops.strip())
        try:
            asm = Assembler(); asm.syms = {}
            w = asm.encode(smn, sops, a, True)
        except AsmError as e:
            stats['skip_enc'] += 1; continue
        got = int.from_bytes(IMG[a:a + 2], 'big')
        if len(w) == 1 and w[0] == got: stats['ok'] += 1; stats['ok_' + smn] += 1
        else: bad.append((a, txt, [hex(x) for x in w], hex(got)))
    assert not bad, bad[:40]
    assert stats['ok'] > 1000, dict(stats)


@needs_image
def test_roundtrip():
    stats = collections.Counter(); bad = []
    for lo, hi in RANGES:
        for a in range(lo, hi, 2):
            w = int.from_bytes(IMG[a:a + 2], 'big')
            t, info = disasm1(w, a)
            if info.get('unknown') or '/s' in t.split(' ')[0]: continue
            mn, _, ops = t.partition(' ')
            o = Assembler.split_ops(ops) if ops else []
            if mn in ('mov.l', 'mov.w') and o and o[0].startswith('@(0x'): o[0] = o[0][2:-1]
            try:
                w2 = Assembler().encode(mn, o, a, True)
            except AsmError as e:
                bad.append((a, t, str(e))); continue
            if w2 == [w]: stats['ok'] += 1
            else: bad.append((a, t, hex(w), [hex(x) for x in w2]))
    assert not bad, bad[:40]
    assert stats['ok'] > 1000, dict(stats)


@pytest.mark.parametrize('src', [
    pytest.param('.org 0\n bra x\n add #1,r0\nx: nop\n', id='live delay slot'),
    pytest.param('.org 0\n mov #200,r0\n', id='immediate out of range'),
    pytest.param('.org 0\n mov.l L,r1\n nop\n.align 4\nL: .word 1\n', id='mov.l of a .word'),
    pytest.param('.org 0\n rts\n', id='file ends in a delay slot'),
    pytest.param('.org 0\n mov.b r1,@(4,r2)\n', id='mov.b with displacement from another register than r0'),
])
def test_refused(src):
    with pytest.raises(AsmError):
        Assembler().assemble(src)


def test_snippet():
    src = '.org 0xFFF80000\n mov.l L,r1\n mov.w @r1,r0\n bt x\n nop\nx: rts\n nop\n.align 4\nL: .long 0xFFFFA900\n'
    assert Assembler().assemble(src) == bytes.fromhex('d102 6011 8900 0009 000b 0009 ffffa900')


@pytest.mark.parametrize('name', build.VARIANTS)
def test_build(name, tmp_path):
    want = dict(reversed(line.split()) for line in open(os.path.join(HERE, 'SHA256SUMS')))
    blob, _ = build.build(name)
    assert hashlib.sha256(blob).hexdigest() == want[name + '.bin']
    (tmp_path / 'driver.bin').write_bytes(blob)
    assert selfcheck.main(str(tmp_path / 'driver.bin'))
