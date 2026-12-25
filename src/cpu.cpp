// Fetch, decode and execute for the ARMv7-M Thumb-2 instruction set.
//
// Layout follows chapter A5 of the ARMv7-M Architecture Reference Manual: one
// function per encoding group, so each can be read next to its table there.
#include "cpu.hpp"

namespace m3 {

namespace {

uint32_t ror(uint32_t v, uint32_t n) { n &= 31; return n ? (v >> n) | (v << (32 - n)) : v; }
int32_t sext(uint32_t v, int bits) { return static_cast<int32_t>(v << (32 - bits)) >> (32 - bits); }
bool bit(uint32_t v, int n) { return v >> n & 1; }

enum Shift { LSL, LSR, ASR, ROR };

// Shift by n (0..255) and report the last bit shifted out.
uint32_t shift_c(uint32_t v, uint32_t type, uint32_t n, bool& carry) {
    if (n == 0) return v;
    switch (type) {
        case LSL:
            if (n > 32) return carry = false, 0;
            carry = v >> (32 - n) & 1;
            return n == 32 ? 0 : v << n;
        case LSR:
            if (n > 32) return carry = false, 0;
            carry = v >> (n - 1) & 1;
            return n == 32 ? 0 : v >> n;
        case ASR:
            if (n >= 32) return carry = v >> 31, static_cast<uint32_t>(static_cast<int32_t>(v) >> 31);
            carry = v >> (n - 1) & 1;
            return static_cast<uint32_t>(static_cast<int32_t>(v) >> n);
        default:
            v = ror(v, n);
            carry = v >> 31;
            return v;
    }
}

// Shift whose amount comes from an instruction field, where 0 has special meanings.
uint32_t shift_imm(uint32_t v, uint32_t type, uint32_t n, bool& carry) {
    if (type == ROR && n == 0) {  // RRX: rotate right by one through carry
        const bool out = v & 1;
        v = (v >> 1) | (uint32_t(carry) << 31);
        carry = out;
        return v;
    }
    if ((type == LSR || type == ASR) && n == 0) n = 32;
    return shift_c(v, type, n, carry);
}

// ThumbExpandImm_C: 12 bits that encode either a repeated byte or a rotated one.
uint32_t expand_imm(uint32_t imm12, bool& carry) {
    const uint32_t b = imm12 & 0xFF;
    if (imm12 >> 10 == 0) {
        switch (imm12 >> 8) {
            case 0: return b;
            case 1: return b << 16 | b;
            case 2: return b << 24 | b << 8;
            default: return b * 0x01010101u;
        }
    }
    const uint32_t v = ror(0x80 | (imm12 & 0x7F), imm12 >> 7);
    carry = v >> 31;
    return v;
}

uint32_t rev16(uint32_t v) { return ((v & 0xFF00FF00) >> 8) | ((v & 0x00FF00FF) << 8); }

}  // namespace

// --------------------------------------------------------------- status register

uint32_t Cpu::xpsr() const {
    return uint32_t(n_) << 31 | uint32_t(z_) << 30 | uint32_t(c_) << 29 | uint32_t(v_) << 28 |
           uint32_t(q_) << 27 | (it_ & 3) << 25 | 1u << 24 | (it_ >> 2) << 10 | uint32_t(ipsr_);
}

void Cpu::set_xpsr(uint32_t v) {
    n_ = bit(v, 31); z_ = bit(v, 30); c_ = bit(v, 29); v_ = bit(v, 28); q_ = bit(v, 27);
}

void Cpu::set_reg(int i, uint32_t v) {
    if (i == 15) r_[15] = pc_ = v & ~1u;
    else r_[i] = i == 13 ? v & ~3u : v;
}

bool Cpu::cond(uint32_t c) const {
    bool r;
    switch (c >> 1) {
        case 0: r = z_; break;
        case 1: r = c_; break;
        case 2: r = n_; break;
        case 3: r = v_; break;
        case 4: r = c_ && !z_; break;
        case 5: r = n_ == v_; break;
        case 6: r = n_ == v_ && !z_; break;
        default: return true;
    }
    return (c & 1) ? !r : r;
}

uint32_t Cpu::add_with_carry(uint32_t a, uint32_t b, uint32_t c, bool set) {
    const uint64_t u = uint64_t(a) + b + c;
    const uint32_t r = static_cast<uint32_t>(u);
    if (set) {
        set_nz(r);
        c_ = u >> 32;
        v_ = (~(a ^ b) & (a ^ r)) >> 31;
    }
    return r;
}

// --------------------------------------------------------------------- step

uint32_t Cpu::step() {
    if (stop_ != Stop::None) return 0;
    cost_ = 1;
    if (check_exc_ && take_pending()) {
        r_[15] = pc_;
        advance(cost_);
        return cost_;
    }
    if (sleeping_) {
        idle();
        advance(cost_);
        return cost_;
    }

    faulted_ = returning_ = false;
    uint32_t hw1 = 0, hw2 = 0;
    if (bad_state_) {  // someone branched to an address without the Thumb bit
        bad_state_ = false;
        fault(kUsageFault, cfsr::INVSTATE);
    } else if (fetch16(pc_, hw1)) {
        const bool wide = (hw1 >> 11) >= 0x1D;
        if (!wide || fetch16(pc_ + 2, hw2)) {
            next_pc_ = pc_ + (wide ? 4 : 2);
            const bool conditional = in_it();
            // BKPT ignores the IT condition.
            if (!conditional || cond(it_ >> 4) || (hw1 >> 8) == 0xBE) {
                if (wide) execute32(hw1, hw2); else execute16(hw1);
            }
            if (!faulted_ && conditional) it_advance();
            instructions_++;
        }
    }
    if (returning_) exception_return(exc_return_);
    else if (!faulted_ && stop_ != Stop::Breakpoint) pc_ = next_pc_;
    r_[15] = pc_;
    advance(cost_);
    if (reset_request_) reset();
    return cost_;
}

uint32_t Cpu::run(uint32_t budget) {
    uint32_t used = 0;
    while (used < budget && stop_ == Stop::None) {
        idle_limit_ = budget - used;
        used += step();
    }
    idle_limit_ = 1u << 30;
    return used;
}

// In handler mode, "branching" to 0xFxxxxxxx is how software returns from an exception.
void Cpu::bx(uint32_t addr) {
    if (ipsr_ != 0 && (addr >> 28) == 0xF) {
        returning_ = true;
        exc_return_ = addr;
        return;
    }
    bad_state_ = !(addr & 1);
    branch(addr);
}

// ---------------------------------------------------------- 16-bit encodings

void Cpu::execute16(uint32_t op) {
    const bool s = !in_it();  // 16-bit ALU ops set flags only outside an IT block
    const uint32_t rd = op & 7, rn = op >> 3 & 7, rm = op >> 6 & 7, imm5 = op >> 6 & 31;
    const uint32_t rdn = op >> 8 & 7, imm8 = op & 0xFF;
    uint32_t v;

    switch (op >> 11) {
        case 0x00: case 0x01: case 0x02: {  // LSL, LSR, ASR (immediate)
            bool carry = c_;
            v = shift_imm(r_[rn], op >> 11, imm5, carry);
            r_[rd] = v;
            if (s) set_nz(v), c_ = carry;
            return;
        }
        case 0x03: {  // ADD, SUB (register or 3-bit immediate)
            const uint32_t b = bit(op, 10) ? rm : r_[rm];
            r_[rd] = bit(op, 9) ? add_with_carry(r_[rn], ~b, 1, s) : add_with_carry(r_[rn], b, 0, s);
            return;
        }
        case 0x04: r_[rdn] = imm8; if (s) set_nz(imm8); return;
        case 0x05: add_with_carry(r_[rdn], ~imm8, 1, true); return;
        case 0x06: r_[rdn] = add_with_carry(r_[rdn], imm8, 0, s); return;
        case 0x07: r_[rdn] = add_with_carry(r_[rdn], ~imm8, 1, s); return;

        case 0x08:
            if (!bit(op, 10)) {  // data processing (register)
                const uint32_t a = r_[rd], b = r_[rn];
                bool carry = c_;
                switch (op >> 6 & 15) {
                    case 0x0: r_[rd] = v = a & b; break;
                    case 0x1: r_[rd] = v = a ^ b; break;
                    case 0x2: r_[rd] = v = shift_c(a, LSL, b & 0xFF, carry); break;
                    case 0x3: r_[rd] = v = shift_c(a, LSR, b & 0xFF, carry); break;
                    case 0x4: r_[rd] = v = shift_c(a, ASR, b & 0xFF, carry); break;
                    case 0x5: r_[rd] = add_with_carry(a, b, c_, s); return;
                    case 0x6: r_[rd] = add_with_carry(a, ~b, c_, s); return;
                    case 0x7: r_[rd] = v = shift_c(a, ROR, b & 0xFF, carry); break;
                    case 0x8: set_nz(a & b); return;
                    case 0x9: r_[rd] = add_with_carry(~b, 0, 1, s); return;
                    case 0xA: add_with_carry(a, ~b, 1, true); return;
                    case 0xB: add_with_carry(a, b, 0, true); return;
                    case 0xC: r_[rd] = v = a | b; break;
                    case 0xD: r_[rd] = v = a * b; break;
                    case 0xE: r_[rd] = v = a & ~b; break;
                    default:  r_[rd] = v = ~b; break;
                }
                if (s) set_nz(v), c_ = carry;
                return;
            } else {  // operations on high registers, BX, BLX
                const uint32_t m = op >> 3 & 15, d = (op >> 4 & 8) | (op & 7);
                switch (op >> 8 & 3) {
                    case 0: write_reg(d, get(d) + get(m)); return;
                    case 1: add_with_carry(get(d), ~get(m), 1, true); return;
                    case 2: write_reg(d, get(m)); return;
                    default: {
                        const uint32_t target = get(m);
                        if (bit(op, 7)) {
                            r_[14] = next_pc_ | 1;
                            bad_state_ = !(target & 1);
                            branch(target);
                        } else {
                            bx(target);
                        }
                        return;
                    }
                }
            }
        case 0x09: if (load((get(15) & ~3u) + imm8 * 4, 4, v)) r_[rdn] = v; return;

        case 0x0A: case 0x0B: {  // load/store, register offset
            const uint32_t a = r_[rn] + r_[rm];
            switch (op >> 9 & 7) {
                case 0: store(a, 4, r_[rd]); return;
                case 1: store(a, 2, r_[rd] & 0xFFFF); return;
                case 2: store(a, 1, r_[rd] & 0xFF); return;
                case 3: if (load(a, 1, v)) r_[rd] = sext(v, 8); return;
                case 4: if (load(a, 4, v)) r_[rd] = v; return;
                case 5: if (load(a, 2, v)) r_[rd] = v; return;
                case 6: if (load(a, 1, v)) r_[rd] = v; return;
                default: if (load(a, 2, v)) r_[rd] = sext(v, 16); return;
            }
        }
        case 0x0C: store(r_[rn] + imm5 * 4, 4, r_[rd]); return;
        case 0x0D: if (load(r_[rn] + imm5 * 4, 4, v)) r_[rd] = v; return;
        case 0x0E: store(r_[rn] + imm5, 1, r_[rd] & 0xFF); return;
        case 0x0F: if (load(r_[rn] + imm5, 1, v)) r_[rd] = v; return;
        case 0x10: store(r_[rn] + imm5 * 2, 2, r_[rd] & 0xFFFF); return;
        case 0x11: if (load(r_[rn] + imm5 * 2, 2, v)) r_[rd] = v; return;
        case 0x12: store(r_[13] + imm8 * 4, 4, r_[rdn]); return;
        case 0x13: if (load(r_[13] + imm8 * 4, 4, v)) r_[rdn] = v; return;
        case 0x14: r_[rdn] = (get(15) & ~3u) + imm8 * 4; return;
        case 0x15: r_[rdn] = r_[13] + imm8 * 4; return;

        case 0x16: case 0x17:  // miscellaneous
            switch (op >> 8 & 15) {
                case 0x0:
                    r_[13] = bit(op, 7) ? r_[13] - (op & 0x7F) * 4 : r_[13] + (op & 0x7F) * 4;
                    return;
                case 0x1: case 0x3: case 0x9: case 0xB:  // CBZ, CBNZ
                    if ((r_[rd] == 0) != bit(op, 11))
                        branch(get(15) + ((op >> 3 & 0x40) | (op >> 2 & 0x3E)));
                    return;
                case 0x2:
                    switch (op >> 6 & 3) {
                        case 0: r_[rd] = sext(r_[rn] & 0xFFFF, 16); return;
                        case 1: r_[rd] = sext(r_[rn] & 0xFF, 8); return;
                        case 2: r_[rd] = r_[rn] & 0xFFFF; return;
                        default: r_[rd] = r_[rn] & 0xFF; return;
                    }
                case 0x4: case 0x5: {  // PUSH
                    const uint32_t list = imm8 | (bit(op, 8) ? 1u << 14 : 0);
                    const uint32_t base = r_[13] - 4 * __builtin_popcount(list);
                    uint32_t a = base;
                    for (int i = 0; i < 15; i++)
                        if (list >> i & 1) {
                            if (!store_aligned(a, r_[i])) return;
                            a += 4;
                        }
                    r_[13] = base;
                    return;
                }
                case 0xC: case 0xD: {  // POP
                    const uint32_t list = imm8 | (bit(op, 8) ? 1u << 15 : 0);
                    uint32_t tmp[16], a = r_[13];
                    for (int i = 0; i < 16; i++)
                        if (list >> i & 1) {
                            if (!load_aligned(a, tmp[i])) return;
                            a += 4;
                        }
                    r_[13] = a;
                    for (int i = 0; i < 8; i++)
                        if (list >> i & 1) r_[i] = tmp[i];
                    if (list >> 15) bx(tmp[15]);
                    return;
                }
                case 0x6:
                    if ((op & 0xFFE8) != 0xB660) return undefined();
                    if (!privileged()) return;  // CPS is ignored in user mode
                    if (op & 2) primask_ = bit(op, 4);
                    if ((op & 1) && (!bit(op, 4) || execution_priority() > -1)) faultmask_ = bit(op, 4);
                    check_exc_ = true;
                    return;
                case 0xA:
                    switch (op >> 6 & 3) {
                        case 0: r_[rd] = __builtin_bswap32(r_[rn]); return;
                        case 1: r_[rd] = rev16(r_[rn]); return;
                        case 3: r_[rd] = sext(rev16(r_[rn]) & 0xFFFF, 16); return;
                        default: return undefined();
                    }
                case 0xE:
                    if (imm8 == 0xAB) semihost(); else stop_ = Stop::Breakpoint;
                    return;
                case 0xF:
                    if (op & 15) { it_ = imm8; return; }  // IT
                    switch (op >> 4 & 15) {
                        case 2: if (event_) event_ = false; else sleeping_ = true; return;  // WFE
                        case 3: sleeping_ = true; check_exc_ = true; return;                 // WFI
                        case 4: event_ = true; return;                                       // SEV
                        default: return;  // NOP, YIELD
                    }
                default: return undefined();
            }

        case 0x18: {  // STMIA
            uint32_t a = r_[rdn];
            for (int i = 0; i < 8; i++)
                if (imm8 >> i & 1) {
                    if (!store_aligned(a, r_[i])) return;
                    a += 4;
                }
            r_[rdn] = a;
            return;
        }
        case 0x19: {  // LDMIA: base is written back unless it was loaded
            uint32_t tmp[8], a = r_[rdn];
            for (int i = 0; i < 8; i++)
                if (imm8 >> i & 1) {
                    if (!load_aligned(a, tmp[i])) return;
                    a += 4;
                }
            r_[rdn] = a;
            for (int i = 0; i < 8; i++)
                if (imm8 >> i & 1) r_[i] = tmp[i];
            return;
        }
        case 0x1A: case 0x1B: {
            const uint32_t c = op >> 8 & 15;
            if (c == 14) return undefined();  // UDF
            if (c == 15) return pend_sync(kSVCall);
            if (cond(c)) branch(get(15) + sext(imm8, 8) * 2);
            return;
        }
        case 0x1C: branch(get(15) + sext(op & 0x7FF, 11) * 2); return;
        default: return undefined();
    }
}

// ---------------------------------------------------------- 32-bit encodings

void Cpu::execute32(uint32_t hw1, uint32_t hw2) {
    const uint32_t op2 = hw1 >> 4 & 0x7F;
    switch (hw1 >> 11 & 3) {
        case 1:
            if (op2 & 0x40) return fault(kUsageFault, cfsr::NOCP);  // no coprocessors, no FPU
            if (op2 & 0x20) {  // data processing (shifted register)
                bool carry = c_;
                const uint32_t b = shift_imm(get(hw2 & 15), hw2 >> 4 & 3,
                                             (hw2 >> 10 & 0x1C) | (hw2 >> 6 & 3), carry);
                return data_op(hw1 >> 5 & 15, bit(hw1, 4), hw1 & 15, hw2 >> 8 & 15, b, carry);
            }
            return (op2 & 4) ? exec_dual_excl_tb(hw1, hw2) : exec_ldm_stm(hw1, hw2);
        case 2:
            if (bit(hw2, 15)) return exec_branch_misc(hw1, hw2);
            return bit(hw1, 9) ? exec_plain_imm(hw1, hw2) : exec_dp_imm(hw1, hw2);
        default:
            if (op2 & 0x40) return fault(kUsageFault, cfsr::NOCP);
            if (!(op2 & 0x20)) return exec_load_store(hw1, hw2);
            if (!(op2 & 0x10)) return exec_dp_reg(hw1, hw2);
            return (op2 & 8) ? exec_long_mul_div(hw1, hw2) : exec_mul(hw1, hw2);
    }
}

// Shared by the "modified immediate" and "shifted register" groups.
void Cpu::data_op(uint32_t op, bool s, uint32_t rn, uint32_t rd, uint32_t b, bool carry) {
    const uint32_t a = rn == 15 ? 0 : r_[rn];
    const bool test_only = rd == 15;  // TST, TEQ, CMN, CMP
    uint32_t v;
    switch (op) {
        case 0: v = a & b; break;
        case 1: v = a & ~b; break;
        case 2: v = rn == 15 ? b : a | b; break;    // MOV when there is no first operand
        case 3: v = rn == 15 ? ~b : a | ~b; break;  // MVN
        case 4: v = a ^ b; break;
        case 8: v = add_with_carry(a, b, 0, s); break;
        case 10: v = add_with_carry(a, b, c_, s); break;
        case 11: v = add_with_carry(a, ~b, c_, s); break;
        case 13: v = add_with_carry(a, ~b, 1, s); break;
        case 14: v = add_with_carry(~a, b, 1, s); break;
        default: return undefined();
    }
    if (s && op <= 4) set_nz(v), c_ = carry;
    if (!test_only) write_reg(rd, v);
}

void Cpu::exec_dp_imm(uint32_t hw1, uint32_t hw2) {
    bool carry = c_;
    const uint32_t imm12 = (hw1 >> 10 & 1) << 11 | (hw2 >> 12 & 7) << 8 | (hw2 & 0xFF);
    const uint32_t imm = expand_imm(imm12, carry);
    data_op(hw1 >> 5 & 15, bit(hw1, 4), hw1 & 15, hw2 >> 8 & 15, imm, carry);
}

void Cpu::exec_plain_imm(uint32_t hw1, uint32_t hw2) {
    const uint32_t rn = hw1 & 15, rd = hw2 >> 8 & 15;
    const uint32_t imm12 = (hw1 >> 10 & 1) << 11 | (hw2 >> 12 & 7) << 8 | (hw2 & 0xFF);
    const uint32_t lsb = (hw2 >> 10 & 0x1C) | (hw2 >> 6 & 3), low5 = hw2 & 31;
    const uint32_t base = rn == 15 ? get(15) & ~3u : r_[rn];
    switch (hw1 >> 4 & 31) {
        case 0x00: write_reg(rd, base + imm12); return;  // ADDW, ADR
        case 0x0A: write_reg(rd, base - imm12); return;  // SUBW, ADR
        case 0x04: r_[rd] = rn << 12 | imm12; return;    // MOVW
        case 0x0C: r_[rd] = (r_[rd] & 0xFFFF) | (rn << 12 | imm12) << 16; return;  // MOVT
        case 0x10: case 0x12: case 0x18: case 0x1A: {    // SSAT, USAT
            const bool is_signed = !bit(hw1, 7), sh = bit(hw1, 5);
            if (sh && lsb == 0) return undefined();  // SSAT16/USAT16 need the DSP extension
            bool dummy = false;
            const int64_t x = static_cast<int32_t>(shift_imm(r_[rn], sh ? ASR : LSL, lsb, dummy));
            const int64_t hi = (int64_t(1) << low5) - 1;
            const int64_t lo = is_signed ? -(int64_t(1) << low5) : 0;
            const int64_t r = x > hi ? hi : x < lo ? lo : x;
            if (r != x) q_ = true;
            r_[rd] = static_cast<uint32_t>(r);
            return;
        }
        case 0x14: r_[rd] = sext(r_[rn] >> lsb & ((2ull << low5) - 1), low5 + 1); return;  // SBFX
        case 0x1C: r_[rd] = r_[rn] >> lsb & ((2ull << low5) - 1); return;                  // UBFX
        case 0x16: {  // BFI, BFC
            if (low5 < lsb) return;
            const uint32_t mask = static_cast<uint32_t>((2ull << (low5 - lsb)) - 1) << lsb;
            const uint32_t src = rn == 15 ? 0 : r_[rn];
            r_[rd] = (r_[rd] & ~mask) | ((src << lsb) & mask);
            return;
        }
        default: return undefined();
    }
}

void Cpu::exec_branch_misc(uint32_t hw1, uint32_t hw2) {
    const uint32_t s = hw1 >> 10 & 1, j1 = hw2 >> 13 & 1, j2 = hw2 >> 11 & 1;
    if (bit(hw2, 12)) {  // B (T4), BL
        const uint32_t i1 = !(j1 ^ s), i2 = !(j2 ^ s);
        const uint32_t imm = s << 24 | i1 << 23 | i2 << 22 | (hw1 & 0x3FF) << 12 | (hw2 & 0x7FF) << 1;
        if (bit(hw2, 14)) r_[14] = next_pc_ | 1;
        return branch(get(15) + sext(imm, 25));
    }
    if (bit(hw2, 14)) return undefined();  // BLX (immediate) would switch to ARM state
    if ((hw1 >> 7 & 7) != 7) {             // B<cond>.W
        if (!cond(hw1 >> 6 & 15)) return;
        const uint32_t imm = s << 20 | j2 << 19 | j1 << 18 | (hw1 & 0x3F) << 12 | (hw2 & 0x7FF) << 1;
        return branch(get(15) + sext(imm, 21));
    }

    const uint32_t sysm = hw2 & 0xFF;
    switch (hw1 >> 4 & 0x7F) {
        case 0x38: case 0x39: {  // MSR
            const uint32_t v = r_[hw1 & 15];
            if (sysm < 4) { if (hw2 & 0x800) set_xpsr(v); return; }
            if (!privileged()) return;
            switch (sysm) {
                case 8: (using_psp() ? sp_bank_[0] : r_[13]) = v & ~3u; return;
                case 9: (using_psp() ? r_[13] : sp_bank_[1]) = v & ~3u; return;
                case 16: primask_ = v & 1; break;
                case 17: basepri_ = v & 0xE0; break;
                case 18:  // BASEPRI_MAX: may only raise the masking level
                    if ((v & 0xE0) && ((v & 0xE0) < basepri_ || basepri_ == 0)) basepri_ = v & 0xE0;
                    break;
                case 19: if (execution_priority() > -1) faultmask_ = v & 1; break;
                case 20: {
                    const bool was = using_psp();
                    control_ = ipsr_ ? (control_ & 2) | (v & 1) : v & 3;
                    switch_sp(using_psp(), was);
                    return;
                }
                default: return;
            }
            check_exc_ = true;
            return;
        }
        case 0x3E: case 0x3F: {  // MRS
            uint32_t v = 0;
            if (sysm < 8) {
                if (!(sysm & 4)) v |= xpsr() & 0xF8000000;
                if (sysm & 1) v |= ipsr_;
            } else if (sysm == 20) {
                v = control_;
            } else if (privileged()) {
                switch (sysm) {
                    case 8: v = msp(); break;
                    case 9: v = psp(); break;
                    case 16: v = primask_; break;
                    case 17: case 18: v = basepri_; break;
                    case 19: v = faultmask_; break;
                    default: break;
                }
            }
            r_[hw2 >> 8 & 15] = v;
            return;
        }
        case 0x3A: {  // wide hints
            const uint32_t h = hw2 & 0xFF;
            if (h == 2) { if (event_) event_ = false; else sleeping_ = true; }
            if (h == 3) sleeping_ = true, check_exc_ = true;
            if (h == 4) event_ = true;
            return;
        }
        case 0x3B:
            if ((hw2 >> 4 & 15) == 2) exclusive_ = false;  // CLREX
            return;  // DSB, DMB, ISB: memory is already strongly ordered here
        default: return undefined();
    }
}

// ----------------------------------------------------------- loads and stores

void Cpu::exec_ldm_stm(uint32_t hw1, uint32_t hw2) {
    const uint32_t rn = hw1 & 15, mode = hw1 >> 7 & 3;
    const bool is_load = bit(hw1, 4), wback = bit(hw1, 5);
    if (mode == 0 || mode == 3) return undefined();
    const uint32_t bytes = 4 * __builtin_popcount(hw2);
    const uint32_t start = mode == 1 ? r_[rn] : r_[rn] - bytes;
    const uint32_t end = mode == 1 ? r_[rn] + bytes : start;
    uint32_t tmp[16], a = start;
    for (int i = 0; i < 16; i++) {
        if (!(hw2 >> i & 1)) continue;
        if (is_load ? !load_aligned(a, tmp[i]) : !store_aligned(a, r_[i])) return;
        a += 4;
    }
    if (wback) r_[rn] = end;
    if (!is_load) return;
    for (int i = 0; i < 15; i++)
        if (hw2 >> i & 1) r_[i] = tmp[i];
    if (hw2 >> 15) bx(tmp[15]);
}

void Cpu::exec_dual_excl_tb(uint32_t hw1, uint32_t hw2) {
    const uint32_t rn = hw1 & 15, rt = hw2 >> 12 & 15, rt2 = hw2 >> 8 & 15, imm = (hw2 & 0xFF) * 4;
    const bool p = bit(hw1, 8), u = bit(hw1, 7), w = bit(hw1, 5), is_load = bit(hw1, 4);
    uint32_t v, v2;
    if (p || w) {  // LDRD, STRD
        const uint32_t base = rn == 15 ? get(15) & ~3u : r_[rn];
        const uint32_t moved = u ? base + imm : base - imm;
        const uint32_t a = p ? moved : base;
        if (is_load) {
            if (!load_aligned(a, v) || !load_aligned(a + 4, v2)) return;
            if (w) r_[rn] = moved;
            r_[rt] = v;
            r_[rt2] = v2;
        } else {
            if (!store_aligned(a, r_[rt]) || !store_aligned(a + 4, r_[rt2])) return;
            if (w) r_[rn] = moved;
        }
        return;
    }
    if (!u) {  // LDREX, STREX
        const uint32_t a = r_[rn] + imm;
        if (is_load) {
            if (load_aligned(a, v)) r_[rt] = v, exclusive_ = true;
        } else if (!exclusive_) {
            r_[rt2] = 1;
        } else if (store_aligned(a, r_[rt])) {
            r_[rt2] = 0;
            exclusive_ = false;
        }
        return;
    }
    const uint32_t kind = hw2 >> 4 & 15;
    if (kind <= 1 && is_load) {  // TBB, TBH: jump through a table of offsets
        const uint32_t base = get(rn), idx = r_[hw2 & 15];
        if (load(kind ? base + idx * 2 : base + idx, kind ? 2 : 1, v)) branch(get(15) + v * 2);
        return;
    }
    if (kind == 4 || kind == 5) {  // LDREXB/H, STREXB/H
        const uint32_t size = kind == 4 ? 1 : 2, a = r_[rn];
        if (a & (size - 1)) return fault(kUsageFault, cfsr::UNALIGNED);
        if (is_load) {
            if (load(a, size, v)) r_[rt] = v, exclusive_ = true;
        } else if (!exclusive_) {
            r_[hw2 & 15] = 1;
        } else if (store(a, size, r_[rt] & (size == 1 ? 0xFF : 0xFFFF))) {
            r_[hw2 & 15] = 0;
            exclusive_ = false;
        }
        return;
    }
    undefined();
}

void Cpu::exec_load_store(uint32_t hw1, uint32_t hw2) {
    const uint32_t rn = hw1 & 15, rt = hw2 >> 12, code = hw1 >> 5 & 3, size = 1u << code;
    const bool is_load = bit(hw1, 4), is_signed = bit(hw1, 8), imm12_form = bit(hw1, 7);
    if (code == 3 || (is_signed && (!is_load || code == 2))) return undefined();

    uint32_t addr, wb = 0;
    bool wback = false;
    if (rn == 15) {
        if (!is_load) return undefined();
        const uint32_t base = get(15) & ~3u;
        addr = imm12_form ? base + (hw2 & 0xFFF) : base - (hw2 & 0xFFF);
    } else if (imm12_form) {
        addr = r_[rn] + (hw2 & 0xFFF);
    } else if (bit(hw2, 11)) {
        const bool p = bit(hw2, 10), u = bit(hw2, 9);
        wback = bit(hw2, 8);
        if (!p && !wback) return undefined();
        wb = u ? r_[rn] + (hw2 & 0xFF) : r_[rn] - (hw2 & 0xFF);
        addr = p ? wb : r_[rn];
        unprivileged_access_ = p && u && !wback;  // LDRT, STRT
    } else {
        if (hw2 >> 6 & 31) return undefined();
        addr = r_[rn] + (r_[hw2 & 15] << (hw2 >> 4 & 3));
    }

    if (!is_load) {
        const uint32_t v = size == 4 ? r_[rt] : r_[rt] & ((1u << (8 * size)) - 1);
        if (store(addr, size, v) && wback) r_[rn] = wb;
    } else if (rt == 15 && size != 4) {
        // PLD, PLI: preload hints do nothing without a cache
    } else {
        uint32_t v;
        if (load(addr, size, v)) {
            if (wback) r_[rn] = wb;
            if (is_signed) v = sext(v, 8 * size);
            if (rt == 15) bx(v); else r_[rt] = v;
        }
    }
    unprivileged_access_ = false;
}

// ------------------------------------------------ register ALU, multiply, divide

void Cpu::exec_dp_reg(uint32_t hw1, uint32_t hw2) {
    const uint32_t op1 = hw1 >> 4 & 15, op2 = hw2 >> 4 & 15;
    const uint32_t rn = hw1 & 15, rd = hw2 >> 8 & 15, rm = hw2 & 15;
    if ((hw2 >> 12) != 15) return undefined();
    if (op1 < 8 && op2 == 0) {  // LSL, LSR, ASR, ROR by register
        bool carry = c_;
        const uint32_t v = shift_c(r_[rn], op1 >> 1, r_[rm] & 0xFF, carry);
        r_[rd] = v;
        if (op1 & 1) set_nz(v), c_ = carry;
        return;
    }
    if (op1 < 8 && (op2 & 8) && rn == 15) {  // sign and zero extension
        const uint32_t v = ror(r_[rm], (op2 & 3) * 8);
        switch (op1) {
            case 0: r_[rd] = sext(v & 0xFFFF, 16); return;
            case 1: r_[rd] = v & 0xFFFF; return;
            case 4: r_[rd] = sext(v & 0xFF, 8); return;
            case 5: r_[rd] = v & 0xFF; return;
            default: return undefined();
        }
    }
    const uint32_t v = r_[rm];
    if (op1 == 9) {
        switch (op2) {
            case 8: r_[rd] = __builtin_bswap32(v); return;
            case 9: r_[rd] = rev16(v); return;
            case 10: {
                uint32_t r = 0;
                for (int i = 0; i < 32; i++) r |= (v >> i & 1) << (31 - i);
                r_[rd] = r;
                return;
            }
            case 11: r_[rd] = sext(rev16(v) & 0xFFFF, 16); return;
            default: return undefined();
        }
    }
    if (op1 == 11 && op2 == 8) { r_[rd] = v ? __builtin_clz(v) : 32; return; }
    undefined();
}

void Cpu::exec_mul(uint32_t hw1, uint32_t hw2) {
    const uint32_t rn = hw1 & 15, ra = hw2 >> 12, rd = hw2 >> 8 & 15, rm = hw2 & 15;
    if ((hw1 >> 4 & 7) != 0 || (hw2 >> 4 & 15) > 1) return undefined();
    const uint32_t product = r_[rn] * r_[rm];
    if (hw2 >> 4 & 1) r_[rd] = r_[ra] - product;             // MLS
    else r_[rd] = ra == 15 ? product : r_[ra] + product;     // MUL, MLA
}

void Cpu::exec_long_mul_div(uint32_t hw1, uint32_t hw2) {
    const uint32_t a = r_[hw1 & 15], b = r_[hw2 & 15], lo = hw2 >> 12, hi = hw2 >> 8 & 15;
    const uint32_t op = hw1 >> 4 & 7, op2 = hw2 >> 4 & 15;
    if (op == 1 || op == 3) {  // SDIV, UDIV
        if (op2 != 15) return undefined();
        cost_ += 5;
        if (b == 0) {
            if (ccr_ & 0x10) return fault(kUsageFault, cfsr::DIVBYZERO);
            r_[hi] = 0;
        } else if (op == 3) {
            r_[hi] = a / b;
        } else {
            r_[hi] = a == 0x80000000u && b == 0xFFFFFFFFu ? a : uint32_t(int32_t(a) / int32_t(b));
        }
        return;
    }
    if (op2 != 0 || op == 5 || op == 7) return undefined();
    cost_ += 3;
    uint64_t r = op & 2 ? uint64_t(a) * b : uint64_t(int64_t(int32_t(a)) * int32_t(b));
    if (op & 4) r += uint64_t(r_[hi]) << 32 | r_[lo];  // SMLAL, UMLAL accumulate
    r_[lo] = uint32_t(r);
    r_[hi] = uint32_t(r >> 32);
}

// ------------------------------------------------------------------ semihosting

void Cpu::semihost() {
    const uint32_t op = r_[0], arg = r_[1];
    uint32_t v = 0;
    auto put = [&](uint32_t c) { if (on_semihost_char) on_semihost_char(char(c)); };
    switch (op) {
        case 0x03: if (debug_read(arg, 1, v)) put(v); return;
        case 0x04:
            for (uint32_t a = arg; debug_read(a, 1, v) && v; a++) put(v);
            return;
        case 0x18: exit_code_ = arg == 0x20026 ? 0 : 1; stop_ = Stop::Exit; return;
        case 0x20:
            debug_read(arg + 4, 4, v);
            exit_code_ = int(v);
            stop_ = Stop::Exit;
            return;
        default: r_[0] = 0xFFFFFFFF; return;
    }
}

}  // namespace m3
