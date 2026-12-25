#!/usr/bin/env python3
"""Generate random, architecturally defined Thumb-2 instructions.

UNPREDICTABLE encodings are avoided on purpose: two correct implementations
may disagree about those, so they prove nothing.
"""
import random, struct, sys

R = random.Random(int(sys.argv[2]) if len(sys.argv) > 2 else 1)
rnd = R.randrange
LO = range(8)
ANY = [*range(13), 14]          # everything except SP and PC
NONE = 255


def reg(exclude=()):
    return R.choice([r for r in ANY if r not in exclude])


def lo(exclude=()):
    return R.choice([r for r in LO if r not in exclude])


def imm12():
    v = rnd(4096)
    return v | 1 if v >> 10 == 0 and v >> 8 else v  # repeated-byte forms need a non-zero byte


def split(v):                    # imm12 -> i, imm3:imm8 fields
    return (v >> 11) << 10, (v >> 8 & 7) << 12 | (v & 255)


# Each generator returns ([halfwords], base register, index register).
def shift_imm(): return [rnd(3) << 11 | rnd(2048)], NONE, NONE
def add_sub(): return [0x1800 | rnd(2048)], NONE, NONE
def imm8_ops(): return [0x2000 | rnd(8192)], NONE, NONE
def dp16(): return [0x4000 | rnd(1024)], NONE, NONE
def extend16(): return [0xB200 | rnd(256)], NONE, NONE
def rev(): return [0xBA00 | R.choice([0, 1, 3]) << 6 | rnd(64)], NONE, NONE
def addr_calc(): return [R.choice([0xA000, 0xA800]) | rnd(2048)], NONE, NONE


def hi_reg():
    op = rnd(3)
    d, m = reg(), reg()
    if op == 1 and d < 8 and m < 8:
        d = R.choice([8, 9, 10, 11, 12, 14])
    return [0x4400 | op << 8 | (d & 8) << 4 | m << 3 | (d & 7)], NONE, NONE


def ls_reg16():
    n, m = R.sample(LO, 2)
    return [0x5000 | rnd(8) << 9 | m << 6 | n << 3 | rnd(8)], n, m


def ls_imm16():
    n = lo()
    return [(0x6000 + (rnd(6) << 11)) | rnd(16) << 6 | n << 3 | rnd(8)], n, NONE


def ldr_sp(): return [0x9800 | rnd(8) << 8 | rnd(8)], NONE, NONE


def multi16():
    n = lo()
    lst = R.randrange(1, 256)
    if rnd(2):
        return [0xC800 | n << 8 | lst], n, NONE
    return [0xC000 | n << 8 | (lst & ~(1 << n) or 1 << ((n + 1) & 7))], n, NONE


def push_pop():
    a = R.randrange(1, 256)
    k = bin(a).count("1")
    b = sum(1 << i for i in R.sample(LO, k))
    return [0xB400 | a, 0xBC00 | b], NONE, NONE


def branch16():
    skipped = imm8_ops()[0][0]
    if rnd(2):
        return [0xD000 | rnd(14) << 8, skipped], NONE, NONE            # b<cond> over one instruction
    return [R.choice([0xB100, 0xB900]) | rnd(8), skipped], NONE, NONE  # cbz / cbnz


def it_block():
    n = R.randrange(1, 4)
    first = rnd(14)
    mask = (rnd(1 << (n - 1)) << (5 - n) | 1 << (4 - n)) & 15
    body = [R.choice([shift_imm, add_sub, imm8_ops, dp16, extend16])()[0][0] for _ in range(n)]
    return [0xBF00 | first << 4 | mask, *body], NONE, NONE


def it_wide():
    code, b, x = R.choice([dp_imm, dp_reg, mul, plain, ls_imm12, ls_imm8])()
    return [0xBF00 | rnd(14) << 4 | 8, *code], b, x


def alu_fields():
    op = R.choice([0, 1, 2, 3, 4, 8, 10, 11, 13, 14])
    s, n, d = rnd(2), reg(), reg()
    if op in (0, 4, 8, 13) and rnd(4) == 0:
        s, d = 1, 15             # TST, TEQ, CMN, CMP
    if op in (2, 3) and rnd(3) == 0:
        n = 15                   # MOV, MVN
    return op << 5 | s << 4 | n, d


def dp_imm():
    f, d = alu_fields()
    i, rest = split(imm12())
    return [0xF000 | i | f, rest | d << 8], NONE, NONE


def dp_shift():
    f, d = alu_fields()
    sh = rnd(32)
    return [0xEA00 | f, (sh >> 2) << 12 | d << 8 | (sh & 3) << 6 | rnd(4) << 4 | reg()], NONE, NONE


def plain():
    k = rnd(8)
    n, d = reg(), reg()
    i, rest = split(rnd(4096))
    if k < 2:
        return [0xF200 | (0xA0 if k else 0) | i | n, rest | d << 8], NONE, NONE       # ADDW, SUBW
    if k < 4:
        return [0xF240 | (0x80 if k == 3 else 0) | i | rnd(16), rest | d << 8], NONE, NONE  # MOVW, MOVT
    lsb = rnd(32)
    f = (lsb >> 2) << 12 | (lsb & 3) << 6 | d << 8
    if k == 4:                   # SSAT, USAT
        sh = rnd(2) if lsb else 0
        return [0xF300 | rnd(2) << 7 | sh << 5 | n, f | rnd(32)], NONE, NONE
    if k == 5:                   # SBFX, UBFX
        return [R.choice([0xF340, 0xF3C0]) | n, f | rnd(32 - lsb)], NONE, NONE
    return [0xF360 | (15 if k == 6 else n), f | R.randrange(lsb, 32)], NONE, NONE     # BFC, BFI


def ls_op():
    return R.choice([(0, 0, 0), (0, 1, 0), (0, 2, 0), (0, 0, 1), (0, 1, 1), (0, 2, 1), (1, 0, 1), (1, 1, 1)])


def ls_head(form):
    sign, size, load = ls_op()
    return 0xF800 | sign << 8 | form << 7 | size << 5 | load << 4


def ls_imm12():
    n = reg()
    return [ls_head(1) | n, reg() << 12 | rnd(100)], n, NONE


def ls_imm8():
    n = reg()
    puw = R.choice([0b100, 0b110, 0b101, 0b111, 0b001, 0b011])
    return [ls_head(0) | n, reg((n,)) << 12 | 0x800 | puw << 8 | rnd(90)], n, NONE


def ls_reg():
    n, m = R.sample(ANY, 2)
    return [ls_head(0) | n, reg() << 12 | rnd(4) << 4 | m], n, m


def dual():
    n = reg()
    t = reg((n,))
    t2 = reg((n, t))
    p, u, w = R.choice([(1, 0, 0), (1, 1, 0), (1, 0, 1), (1, 1, 1), (0, 0, 1), (0, 1, 1)])
    return [0xE840 | p << 8 | u << 7 | w << 5 | rnd(2) << 4 | n, t << 12 | t2 << 8 | rnd(20)], n, NONE


def multi():
    n = reg()
    regs = [r for r in ANY if r != n]
    lst = sum(1 << r for r in R.sample(regs, R.randrange(2, 13)))
    return [0xE800 | R.choice([1, 2]) << 7 | rnd(2) << 5 | rnd(2) << 4 | n, lst], n, NONE


def exclusive():
    n = reg()
    t = reg((n,))
    d = reg((n, t))
    v = reg((d,))
    if rnd(2):
        i = rnd(20)
        return [0xE850 | n, t << 12 | 0xF00 | i, 0xE840 | n, v << 12 | d << 8 | i], n, NONE
    k = R.choice([0x40, 0x50])
    return [0xE8D0 | n, t << 12 | 0xF0F | k, 0xE8C0 | n, v << 12 | 0xF00 | k | d], n, NONE


def dp_reg():
    k = rnd(3)
    m, d = reg(), reg()
    if k == 0:
        return [0xFA00 | rnd(8) << 4 | reg(), 0xF000 | d << 8 | m], NONE, NONE
    if k == 1:
        return [0xFA00 | R.choice([0, 1, 4, 5]) << 4 | 15, 0xF080 | d << 8 | rnd(4) << 4 | m], NONE, NONE
    if rnd(4) == 0:
        return [0xFAB0 | m, 0xF080 | d << 8 | m], NONE, NONE
    return [0xFA90 | m, 0xF080 | d << 8 | rnd(4) << 4 | m], NONE, NONE


def mul():
    k = rnd(3)
    a = 15 if k == 0 else reg()
    return [0xFB00 | reg(), a << 12 | reg() << 8 | (k == 1) << 4 | reg()], NONE, NONE


def long_mul_div():
    if rnd(2):
        return [R.choice([0xFB90, 0xFBB0]) | reg(), 0xF0F0 | reg() << 8 | reg()], NONE, NONE
    a, b = R.sample(ANY, 2)
    return [R.choice([0xFB80, 0xFBA0, 0xFBC0, 0xFBE0]) | reg(), a << 12 | b << 8 | reg()], NONE, NONE


def status():
    if rnd(2):
        return [0xF3EF, 0x8000 | reg() << 8], NONE, NONE   # MRS APSR
    return [0xF380 | reg(), 0x8800], NONE, NONE            # MSR APSR_nzcvq


KINDS = [shift_imm, add_sub, imm8_ops, dp16, extend16, rev, addr_calc, hi_reg, ls_reg16, ls_imm16, ldr_sp,
         multi16, push_pop, branch16, it_block, it_wide, dp_imm, dp_imm, dp_shift, dp_shift, plain, plain,
         ls_imm12, ls_imm8, ls_reg, dual, multi, exclusive, dp_reg, dp_reg, mul, long_mul_div, status]

count = int(sys.argv[1])
with open("build/cases.bin", "wb") as f:
    for _ in range(count):
        code, base, index = R.choice(KINDS)()
        n = len(code)
        code = (code + [0xBF00] * 4)[:4]
        f.write(struct.pack("<I4H4B", rnd(1 << 32), *code, n, base, index, 0))
