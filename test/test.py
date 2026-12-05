# cocotb tests for tt_um_dyn_prec_mac. Python reference model + directed/random/saturation tests.
import random
import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, Timer

# cmd encodings (uio_in[2:0]); byte_sel = uio_in[4:3]
LDA, MAC, CLR, CLRS, CFG, ASR, NOP = 0, 1, 2, 3, 4, 5, 6
A4, W4, SA, CLAMP, STAT = 1, 2, 4, 8, 16


def s4(v):  v &= 0xF;    return v - 16 if v & 8 else v
def s8(v):  v &= 0xFF;   return v - 256 if v & 0x80 else v
def s16(v): v &= 0xFFFF; return v - 65536 if v & 0x8000 else v
def s32(v): v &= 0xFFFFFFFF; return v - (1 << 32) if v & 0x80000000 else v
def sat(v, bits):
    hi, lo = (1 << (bits - 1)) - 1, -(1 << (bits - 1))
    return (hi, True) if v > hi else (lo, True) if v < lo else (v, False)


class Ref:
    def __init__(s): s.a = 0; s.acc = 0; s.sh = 0; s.sl = 0; s.cfg = 0; s.cnt = 0
    def split(s):
        a4, w4, sa = s.cfg & 1, (s.cfg >> 1) & 1, (s.cfg >> 2) & 1
        return bool((a4 ^ w4) or (a4 and w4 and sa))
    def mac(s, w):
        a4, w4 = s.cfg & 1, (s.cfg >> 1) & 1
        if not a4 and not w4: p0, p1 = s8(s.a) * s8(w), 0
        elif a4 and w4:       p0, p1 = s4(s.a) * s4(w), s4(s.a >> 4) * s4(w >> 4)
        elif not a4 and w4:   p0, p1 = s8(s.a) * s4(w), s8(s.a) * s4(w >> 4)
        else:                 p0, p1 = s4(s.a) * s8(w), s4(s.a >> 4) * s8(w)
        if s.split():
            lo, f0 = sat(s16(s.acc) + p0, 16)
            hi, f1 = sat(s16(s.acc >> 16) + p1, 16)
            s.acc = ((hi & 0xFFFF) << 16) | (lo & 0xFFFF)
            s.sl |= f0; s.sh |= f1
        else:
            v, f = sat(s32(s.acc) + p0 + p1, 32)
            s.acc = v & 0xFFFFFFFF; s.sh |= f
        an = ((s.a >> 4) & 0xF) == (0xF if (s.a >> 3) & 1 else 0)
        wn = ((w >> 4) & 0xF) == (0xF if (w >> 3) & 1 else 0)
        if not (a4 and w4) and (a4 or an) and (w4 or wn) and s.cnt < 255: s.cnt += 1
    def asr(s):
        if s.split():
            s.acc = (((s16(s.acc >> 16) >> 1) & 0xFFFF) << 16) | ((s16(s.acc) >> 1) & 0xFFFF)
        else:
            s.acc = (s32(s.acc) >> 1) & 0xFFFFFFFF
    def out(s, bs):
        if s.cfg & STAT: return s.cnt
        if s.cfg & CLAMP:
            v = s16(s.acc >> 16) if (s.split() and bs & 1) else s16(s.acc) if s.split() else s32(s.acc)
            return max(-128, min(127, v)) & 0xFF
        return (s.acc >> (8 * bs)) & 0xFF


# ---------------- helpers ----------------
async def init(dut):
    try:    clk = Clock(dut.clk, 10, "us")
    except TypeError: clk = Clock(dut.clk, 10, units="us")
    cocotb.start_soon(clk.start())
    dut.ena.value = 1; dut.ui_in.value = 0; dut.uio_in.value = 0; dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 2)
    await Timer(1, "us")

async def cmd(dut, c, u=0, bs=0):
    dut.uio_in.value = (bs << 3) | c
    dut.ui_in.value = u
    await ClockCycles(dut.clk, 1)
    await Timer(1, "us")        # let registers settle after the edge

async def rd(dut, bs):
    dut.uio_in.value = (bs << 3) | NOP
    await Timer(1, "us")
    return int(dut.uo_out.value)

async def check(dut, r, outs=False):
    """Compare accumulator (raw bytes), sat flags, oe; optionally the active readout path."""
    assert int(dut.uio_oe.value) == 0xC0
    assert int(dut.uio_out.value) >> 6 == (r.sh << 1) | r.sl, f"sat flags {int(dut.uio_out.value)>>6:02b} exp {(r.sh<<1)|r.sl:02b}"
    if outs or not (r.cfg & (CLAMP | STAT)):
        for bs in range(4):
            got = await rd(dut, bs)
            assert got == r.out(bs), f"cfg={r.cfg:05b} bs={bs} got={got:#04x} exp={r.out(bs):#04x} acc={r.acc:#010x}"

async def setcfg(dut, r, c):
    await cmd(dut, CFG, c); r.cfg = c & 0x1F

async def clear(dut, r):
    await cmd(dut, CLR); r.acc = 0; r.sh = r.sl = 0

async def lda(dut, r, a):
    await cmd(dut, LDA, a); r.a = a

async def mac(dut, r, w):
    await cmd(dut, MAC, w); r.mac(w)

CORNERS = [0x00, 0x01, 0x07, 0x08, 0x0F, 0x10, 0x70, 0x77, 0x78, 0x7F, 0x80, 0x81, 0x88, 0xF0, 0xF7, 0xF8, 0xFF]


@cocotb.test()
async def test_reset_state(dut):
    await init(dut)
    r = Ref()
    await check(dut, r)
    assert int(dut.uio_oe.value) == 0xC0


@cocotb.test()
async def test_modes_corners(dut):
    """All 8 mode/ST/SA configs x pairwise corner operands."""
    await init(dut); r = Ref()
    for c in range(8):
        await setcfg(dut, r, c)
        for a in CORNERS:
            await clear(dut, r); await lda(dut, r, a)
            for w in CORNERS:
                await mac(dut, r, w)
                await check(dut, r)
                await clear(dut, r)
                # keep A loaded; re-run MAC from zero for next W


@cocotb.test()
async def test_modes_random(dut):
    rng = random.Random(1)
    await init(dut); r = Ref()
    for c in range(8):
        await setcfg(dut, r, c)
        for _ in range(300):
            await clear(dut, r); await lda(dut, r, rng.randrange(256))
            for _ in range(rng.randrange(1, 6)):
                await mac(dut, r, rng.randrange(256))
            await check(dut, r)


@cocotb.test()
async def test_random_stream(dut):
    """Random commands incl. config changes, ASR, clears, nops; raw-bit reference."""
    rng = random.Random(7)
    await init(dut); r = Ref()
    ext = [0x80, 0x7F, 0x88, 0x78, 0xF8, 0x08, 0x07]
    for i in range(4000):
        k = rng.randrange(64)
        if k == 0:   await setcfg(dut, r, rng.randrange(32))
        elif k < 4:  await lda(dut, r, rng.choice(ext) if rng.random() < .7 else rng.randrange(256))
        elif k == 4: await cmd(dut, ASR); r.asr()
        elif k == 5: await cmd(dut, CLRS); r.sh = r.sl = 0; r.cnt = 0
        elif k == 6: await cmd(dut, rng.choice([6, 7]), rng.randrange(256))
        elif k == 7 and rng.random() < .3: await clear(dut, r)
        else:        await mac(dut, r, rng.choice(ext) if rng.random() < .7 else rng.randrange(256))
        await check(dut, r, outs=(i % 5 == 0))


@cocotb.test()
async def test_saturation_split(dut):
    """16-bit lane saturation (both directions, both lanes), sticky flags, flag clear."""
    await init(dut); r = Ref()
    for cfg, a, w in [(A4 | W4 | SA, 0x88, 0x88), (A4 | W4 | SA, 0x87, 0x88), (W4, 0x80, 0x88), (A4, 0x88, 0x80), (A4, 0x78, 0x80)]:
        await setcfg(dut, r, cfg); await clear(dut, r); await lda(dut, r, a)
        for _ in range(700):
            await mac(dut, r, w)
        await check(dut, r)
        assert r.sh or r.sl, "expected a saturation event"
        await cmd(dut, CLRS); r.sh = r.sl = 0; r.cnt = 0
        await check(dut, r)


@cocotb.test()
async def test_saturation_wide(dut):
    """32-bit rails: hold MAC for >131072 cycles (one long wait, fast)."""
    await init(dut)
    for a, w, exp in [(0x80, 0x80, 0x7FFFFFFF), (0x80, 0x7F, 0x80000000)]:
        await cmd(dut, CLR); await cmd(dut, LDA, a)
        dut.uio_in.value = MAC; dut.ui_in.value = w
        await ClockCycles(dut.clk, 140000)
        await Timer(1, "us")
        assert int(dut.uio_out.value) >> 7 == 1, "sat_hi flag not set"
        got = 0
        for bs in range(4): got |= (await rd(dut, bs)) << (8 * bs)
        assert got == exp, f"{got:#x} != {exp:#x}"
        # stays clamped on further MACs
        dut.uio_in.value = MAC
        await ClockCycles(dut.clk, 10); await Timer(1, "us")
        got = 0
        for bs in range(4): got |= (await rd(dut, bs)) << (8 * bs)
        assert got == exp


@cocotb.test()
async def test_clamp_stat_asr(dut):
    """int8 clamp readout (wide + both lanes), narrow counter, ASR, clear cmds."""
    rng = random.Random(3)
    await init(dut); r = Ref()
    for c in [CLAMP, CLAMP | A4 | W4 | SA, CLAMP | W4, CLAMP | A4, STAT]:
        await setcfg(dut, r, c); await clear(dut, r); await cmd(dut, CLRS); r.cnt = 0
        for _ in range(60):
            await lda(dut, r, rng.choice([0x03, 0xFD, 0x7F, 0x80, rng.randrange(256)]))
            for _ in range(rng.randrange(1, 5)):
                await mac(dut, r, rng.choice([0x02, 0xFE, 0x7F, 0x80, rng.randrange(256)]))
            if rng.random() < .3: await cmd(dut, ASR); r.asr()
            await check(dut, r, outs=True)
    # counter saturates at 255 and clears with CLRS
    await setcfg(dut, r, STAT); await cmd(dut, CLRS); r.cnt = 0
    await lda(dut, r, 0x01)
    for _ in range(300): await mac(dut, r, 0x01)
    assert await rd(dut, 0) == 255 == r.cnt
    await cmd(dut, CLRS); r.cnt = 0
    assert await rd(dut, 0) == 0
