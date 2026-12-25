// Thumb-2 disassembler. Output matches `arm-none-eabi-objdump -d`, which is
// what tests/disasm_vs_objdump.py checks it against.
#include <cstdarg>
#include <cstdio>

#include "machine.hpp"

namespace m3 {
namespace {

const char* const R[16] = {"r0", "r1", "r2", "r3", "r4", "r5", "r6", "r7",
                           "r8", "r9", "sl", "fp", "ip", "sp", "lr", "pc"};
const char* const CC[16] = {"eq", "ne", "cs", "cc", "mi", "pl", "vs", "vc",
                            "hi", "ls", "ge", "lt", "gt", "le", "", ""};
const char* const SH[4] = {"lsl", "lsr", "asr", "ror"};

std::string fmt(const char* f, ...) {
    char buf[160];
    va_list ap;
    va_start(ap, f);
    vsnprintf(buf, sizeof buf, f, ap);
    va_end(ap);
    return buf;
}

int32_t sext(uint32_t v, int bits) { return int32_t(v << (32 - bits)) >> (32 - bits); }

std::string reglist(uint32_t list) {
    std::string s = "{";
    for (int i = 0; i < 16; i++)
        if (list >> i & 1) s += (s.size() > 1 ? ", " : "") + std::string(R[i]);
    return s + "}";
}

uint32_t expand_imm(uint32_t imm12) {
    const uint32_t b = imm12 & 0xFF;
    switch (imm12 >> 8) {
        case 0: return b;
        case 1: return b << 16 | b;
        case 2: return b << 24 | b << 8;
        case 3: return b * 0x01010101u;
        default: {
            const uint32_t v = 0x80 | (imm12 & 0x7F), n = imm12 >> 7;
            return v >> n | v << (32 - n);
        }
    }
}

const char* special_reg(uint32_t sysm) {
    switch (sysm) {
        case 0: return "CPSR_f"; case 1: return "IAPSR"; case 2: return "EAPSR"; case 3: return "PSR";
        case 5: return "IPSR"; case 6: return "EPSR"; case 7: return "IEPSR";
        case 8: return "MSP"; case 9: return "PSP"; case 16: return "PRIMASK";
        case 17: return "BASEPRI"; case 18: return "BASEPRI_MAX"; case 19: return "FAULTMASK";
        case 20: return "CONTROL"; default: return "?";
    }
}

std::string thumb16(uint32_t pc, uint32_t op) {
    const char *rd = R[op & 7], *rn = R[op >> 3 & 7], *rm = R[op >> 6 & 7], *r8 = R[op >> 8 & 7];
    const uint32_t imm5 = op >> 6 & 31, imm8 = op & 0xFF;
    switch (op >> 11) {
        case 0: if (!imm5) return fmt("movs %s, %s", rd, rn); [[fallthrough]];
        case 1: case 2:
            return fmt("%ss %s, %s, #%u", SH[op >> 11], rd, rn, imm5 || op >> 11 == 0 ? imm5 : 32);
        case 3:
            if (op >> 10 & 1) return fmt("%ss %s, %s, #%u", op >> 9 & 1 ? "sub" : "add", rd, rn, op >> 6 & 7);
            return fmt("%ss %s, %s, %s", op >> 9 & 1 ? "sub" : "add", rd, rn, rm);
        case 4: return fmt("movs %s, #%u", r8, imm8);
        case 5: return fmt("cmp %s, #%u", r8, imm8);
        case 6: return fmt("adds %s, #%u", r8, imm8);
        case 7: return fmt("subs %s, #%u", r8, imm8);
        case 8: {
            if (!(op >> 10 & 1)) {
                static const char* const n[16] = {"ands", "eors", "lsls", "lsrs", "asrs", "adcs", "sbcs", "rors",
                                                  "tst", "negs", "cmp", "cmn", "orrs", "muls", "bics", "mvns"};
                const uint32_t o = op >> 6 & 15;
                if (o == 13) return fmt("muls %s, %s", rd, rn);
                return fmt("%s %s, %s", n[o], rd, rn);
            }
            const char *m = R[op >> 3 & 15], *d = R[(op >> 4 & 8) | (op & 7)];
            switch (op >> 8 & 3) {
                case 0: return fmt("add %s, %s", d, m);
                case 1: return fmt("cmp %s, %s", d, m);
                case 2: return op == 0x46C0 ? "nop" : fmt("mov %s, %s", d, m);
                default: return fmt("%s %s", op & 0x80 ? "blx" : "bx", m);
            }
        }
        case 9: return fmt("ldr %s, [pc, #%u]", r8, imm8 * 4);
        case 10: case 11: {
            static const char* const n[8] = {"str", "strh", "strb", "ldrsb", "ldr", "ldrh", "ldrb", "ldrsh"};
            return fmt("%s %s, [%s, %s]", n[op >> 9 & 7], rd, rn, rm);
        }
        case 12: case 13: case 14: case 15: case 16: case 17: {
            static const char* const n[6] = {"str", "ldr", "strb", "ldrb", "strh", "ldrh"};
            static const int scale[3] = {4, 1, 2};
            const int k = (op >> 11) - 12;
            return fmt("%s %s, [%s, #%u]", n[k], rd, rn, imm5 * scale[k / 2]);
        }
        case 18: return fmt("str %s, [sp, #%u]", r8, imm8 * 4);
        case 19: return fmt("ldr %s, [sp, #%u]", r8, imm8 * 4);
        case 20: return fmt("add %s, pc, #%u", r8, imm8 * 4);
        case 21: return fmt("add %s, sp, #%u", r8, imm8 * 4);
        case 22: case 23:
            switch (op >> 8 & 15) {
                case 0: return fmt("%s sp, #%u", op & 0x80 ? "sub" : "add", (op & 0x7F) * 4);
                case 1: case 3: case 9: case 11:
                    return fmt("%s %s, %x", op & 0x800 ? "cbnz" : "cbz", rd,
                               pc + 4 + ((op >> 3 & 0x40) | (op >> 2 & 0x3E)));
                case 2: {
                    static const char* const n[4] = {"sxth", "sxtb", "uxth", "uxtb"};
                    return fmt("%s %s, %s", n[op >> 6 & 3], rd, rn);
                }
                case 4: case 5: return "push " + reglist(imm8 | (op & 0x100) << 6);
                case 12: case 13: return "pop " + reglist(imm8 | (op & 0x100) << 7);
                case 6:
                    if ((op & 0xFFE8) == 0xB660)
                        return fmt("cpsi%s %s%s", op & 16 ? "d" : "e", op & 2 ? "i" : "", op & 1 ? "f" : "");
                    break;
                case 10: {
                    static const char* const n[4] = {"rev", "rev16", nullptr, "revsh"};
                    if (n[op >> 6 & 3]) return fmt("%s %s, %s", n[op >> 6 & 3], rd, rn);
                    break;
                }
                case 14: return fmt("bkpt 0x%04x", imm8);
                case 15: {
                    if (!(op & 15)) {
                        static const char* const n[5] = {"nop", "yield", "wfe", "wfi", "sev"};
                        return (op >> 4 & 15) < 5 ? n[op >> 4 & 15] : "nop";
                    }
                    const uint32_t first = op >> 4 & 15, mask = op & 15;
                    std::string t = "it";
                    const int extra = 3 - __builtin_ctz(mask);
                    for (int i = 0; i < extra; i++) t += (mask >> (3 - i) & 1) == (first & 1) ? "t" : "e";
                    return t + " " + (first == 14 ? "al" : CC[first]);
                }
                default: break;
            }
            break;
        case 24: return fmt("stmia %s!, %s", r8, reglist(imm8).c_str());
        case 25:
            return fmt("ldmia %s%s, %s", r8, imm8 >> (op >> 8 & 7) & 1 ? "" : "!", reglist(imm8).c_str());
        case 26: case 27: {
            const uint32_t c = op >> 8 & 15;
            if (c == 14) return fmt("udf #%u", imm8);
            if (c == 15) return fmt("svc %u", imm8);
            return fmt("b%s.n %x", CC[c], pc + 4 + sext(imm8, 8) * 2);
        }
        case 28: return fmt("b.n %x", pc + 4 + sext(op & 0x7FF, 11) * 2);
        default: break;
    }
    return fmt(".short 0x%04x", op);
}

std::string thumb32(uint32_t pc, uint32_t h1, uint32_t h2) {
    const std::string bad = fmt(".word 0x%04x%04x", h1, h2);
    const uint32_t n = h1 & 15, d = h2 >> 8 & 15, t = h2 >> 12, m = h2 & 15;
    const uint32_t imm12 = (h1 >> 10 & 1) << 11 | (h2 >> 12 & 7) << 8 | (h2 & 0xFF);
    const uint32_t sh_n = (h2 >> 10 & 0x1C) | (h2 >> 6 & 3), sh_t = h2 >> 4 & 3;
    const bool S = h1 >> 4 & 1, L = S, W = h1 >> 5 & 1;
    const uint32_t group = h1 >> 11 & 3, op2 = h1 >> 4 & 0x7F;

    // ALU operations shared by the immediate and shifted-register forms.
    auto alu = [&](const std::string& operand, bool imm) -> std::string {
        const uint32_t op = h1 >> 5 & 15;
        static const char* const names[16] = {"and", "bic", "orr", "orn", "eor", 0, 0, 0,
                                              "add", 0, "adc", "sbc", 0, "sub", "rsb", 0};
        if (!names[op]) return bad;
        const char* w = ".w";
        if (d == 15 && S) {
            const char* tn = op == 0 ? "tst" : op == 4 ? "teq" : op == 8 ? "cmn" : op == 13 ? "cmp" : nullptr;
            if (tn) return fmt("%s%s %s, %s", tn, op == 4 ? "" : w, R[n], operand.c_str());
        }
        if (n == 15 && op == 2) {
            if (!imm && sh_n == 0 && sh_t == 0) return fmt("mov%s.w %s, %s", S ? "s" : "", R[d], R[m]);
            if (!imm) {
                if (sh_t == 3 && sh_n == 0) return fmt("mov%s.w %s, %s, rrx", S ? "s" : "", R[d], R[m]);
                return fmt("mov%s.w %s, %s, %s #%u", S ? "s" : "", R[d], R[m], SH[sh_t], sh_n ? sh_n : 32);
            }
            return fmt("mov%s.w %s, %s", S ? "s" : "", R[d], operand.c_str());
        }
        if (n == 15 && op == 3) return fmt("mvn%s.w %s, %s", S ? "s" : "", R[d], operand.c_str());
        if (op == 3 || op == 14) w = "";
        return fmt("%s%s%s %s, %s, %s", names[op], S ? "s" : "", w, R[d], R[n], operand.c_str());
    };

    if (group == 1) {
        if (op2 & 0x40) return bad;
        if (op2 & 0x20) {
            std::string o = R[m];
            if (sh_t == 3 && sh_n == 0) o += ", rrx";
            else if (sh_n || sh_t) o += fmt(", %s #%u", SH[sh_t], sh_n ? sh_n : 32);
            return alu(o, false);
        }
        if (!(op2 & 4)) {
            const uint32_t mode = h1 >> 7 & 3;
            if (mode == 0 || mode == 3) return bad;
            if (n == 13 && W && L && mode == 1) return "ldmia.w sp!, " + reglist(h2);
            if (n == 13 && W && !L && mode == 2) return "stmdb sp!, " + reglist(h2);
            return fmt("%s%s%s %s%s, %s", L ? "ldm" : "stm", mode == 1 ? "ia" : "db", mode == 1 ? ".w" : "",
                       R[n], W ? "!" : "", reglist(h2).c_str());
        }
        const bool P = h1 >> 8 & 1, U = h1 >> 7 & 1;
        const uint32_t imm = (h2 & 0xFF) * 4;
        if (P || W) {
            const char* op = L ? "ldrd" : "strd";
            if (!P) return fmt("%s %s, %s, [%s], #%s%u", op, R[t], R[d], R[n], U ? "" : "-", imm);
            if (!imm && U) return fmt("%s %s, %s, [%s]", op, R[t], R[d], R[n]);
            return fmt("%s %s, %s, [%s, #%s%u]%s", op, R[t], R[d], R[n], U ? "" : "-", imm, W ? "!" : "");
        }
        if (!U) {
            const std::string a = imm ? fmt("[%s, #%u]", R[n], imm) : fmt("[%s]", R[n]);
            return L ? fmt("ldrex %s, %s", R[t], a.c_str()) : fmt("strex %s, %s, %s", R[d], R[t], a.c_str());
        }
        switch (h2 >> 4 & 15) {
            case 0: if (L) return fmt("tbb [%s, %s]", R[n], R[m]); break;
            case 1: if (L) return fmt("tbh [%s, %s, lsl #1]", R[n], R[m]); break;
            case 4: case 5: {
                const char* x = (h2 >> 4 & 1) ? "h" : "b";
                return L ? fmt("ldrex%s %s, [%s]", x, R[t], R[n]) : fmt("strex%s %s, %s, [%s]", x, R[m], R[t], R[n]);
            }
            default: break;
        }
        return bad;
    }

    if (group == 2) {
        if (h2 >> 15) {
            const uint32_t s = h1 >> 10 & 1, j1 = h2 >> 13 & 1, j2 = h2 >> 11 & 1;
            if (h2 >> 12 & 1) {
                const uint32_t i = s << 24 | (!(j1 ^ s)) << 23 | (!(j2 ^ s)) << 22 | (h1 & 0x3FF) << 12 | (h2 & 0x7FF) << 1;
                return fmt("%s %x", h2 >> 14 & 1 ? "bl" : "b.w", pc + 4 + sext(i, 25));
            }
            if (h2 >> 14 & 1) return bad;
            if ((h1 >> 7 & 7) != 7) {
                const uint32_t i = s << 20 | j2 << 19 | j1 << 18 | (h1 & 0x3F) << 12 | (h2 & 0x7FF) << 1;
                return fmt("b%s.w %x", CC[h1 >> 6 & 15], pc + 4 + sext(i, 21));
            }
            switch (op2) {
                case 0x38: return fmt("msr %s, %s", special_reg(h2 & 0xFF), R[n]);
                case 0x3E: return fmt("mrs %s, %s", R[d], (h2 & 0xFF) == 0 ? "CPSR" : special_reg(h2 & 0xFF));
                case 0x3A: {
                    static const char* const h[5] = {"nop.w", "yield.w", "wfe.w", "wfi.w", "sev.w"};
                    return (h2 & 0xFF) < 5 ? h[h2 & 0xFF] : "nop.w";
                }
                case 0x3B:
                    switch (h2 >> 4 & 15) {
                        case 2: return "clrex";
                        case 4: return "dsb sy";
                        case 5: return "dmb sy";
                        case 6: return "isb sy";
                        default: return bad;
                    }
                default: return bad;
            }
        }
        if (!(h1 >> 9 & 1)) {
            const uint32_t v = expand_imm(imm12);
            return alu(fmt("#%u", v), true);
        }
        const uint32_t low5 = h2 & 31, wide = n << 12 | imm12;
        switch (h1 >> 4 & 31) {
            case 0x00: return n == 15 ? fmt("addw %s, pc, #%u", R[d], imm12) : fmt("addw %s, %s, #%u", R[d], R[n], imm12);
            case 0x0A: return n == 15 ? fmt("subw %s, pc, #%u", R[d], imm12) : fmt("subw %s, %s, #%u", R[d], R[n], imm12);
            case 0x04: return fmt("movw %s, #%u", R[d], wide);
            case 0x0C: return fmt("movt %s, #%u", R[d], wide);
            case 0x10: case 0x12: case 0x18: case 0x1A: {
                const bool sg = !(h1 >> 7 & 1);
                std::string o = fmt("%s %s, #%u, %s", sg ? "ssat" : "usat", R[d], sg ? low5 + 1 : low5, R[n]);
                if (sh_n) o += fmt(", %s #%u", h1 >> 5 & 1 ? "asr" : "lsl", sh_n);
                return o;
            }
            case 0x14: return fmt("sbfx %s, %s, #%u, #%u", R[d], R[n], sh_n, low5 + 1);
            case 0x1C: return fmt("ubfx %s, %s, #%u, #%u", R[d], R[n], sh_n, low5 + 1);
            case 0x16:
                if (n == 15) return fmt("bfc %s, #%u, #%u", R[d], sh_n, low5 + 1 - sh_n);
                return fmt("bfi %s, %s, #%u, #%u", R[d], R[n], sh_n, low5 + 1 - sh_n);
            default: return bad;
        }
    }

    if (op2 & 0x40) return bad;
    if (!(op2 & 0x20)) {
        const uint32_t code = h1 >> 5 & 3;
        const bool sg = h1 >> 8 & 1;
        if (code == 3 || (sg && (!L || code == 2))) return bad;
        static const char* const sz[3] = {"b", "h", ""};
        std::string op = std::string(L ? "ldr" : "str") + (sg ? "s" : "") + sz[code];
        const char* rt = R[t];
        const bool hint = L && t == 15 && code != 2;
        if (hint) op = sg ? "pli" : "pld";
        auto out = [&](const std::string& a, bool w) {
            return hint ? op + " " + a : op + (w ? ".w " : " ") + rt + ", " + a;
        };
        if (n == 15) {
            const bool U = h1 >> 7 & 1;
            return out(fmt("[pc, #%s%u]", U ? "" : "-", h2 & 0xFFF), true);
        }
        if (h1 >> 7 & 1) return out((h2 & 0xFFF) ? fmt("[%s, #%u]", R[n], h2 & 0xFFF) : fmt("[%s]", R[n]), true);
        if (h2 >> 11 & 1) {
            const bool P = h2 >> 10 & 1, U = h2 >> 9 & 1, w = h2 >> 8 & 1;
            const uint32_t imm = h2 & 0xFF;
            if (!P && !w) return bad;
            if (P && U && !w) {
                op += "t";
                return out(imm ? fmt("[%s, #%u]", R[n], imm) : fmt("[%s]", R[n]), false);
            }
            if (!P) return out(fmt("[%s], #%s%u", R[n], U || !imm ? "" : "-", imm), true);
            if (!imm) return out(fmt("[%s]%s", R[n], w ? "!" : ""), true);
            return out(fmt("[%s, #%s%u]%s", R[n], U ? "" : "-", imm, w ? "!" : ""), true);
        }
        if (h2 >> 6 & 31) return bad;
        const uint32_t s = h2 >> 4 & 3;
        return out(s ? fmt("[%s, %s, lsl #%u]", R[n], R[m], s) : fmt("[%s, %s]", R[n], R[m]), true);
    }
    if (!(op2 & 0x10)) {
        const uint32_t op1 = h1 >> 4 & 15, o2 = h2 >> 4 & 15;
        if (t != 15) return bad;
        if (op1 < 8 && o2 == 0) return fmt("%s%s.w %s, %s, %s", SH[op1 >> 1], op1 & 1 ? "s" : "", R[d], R[n], R[m]);
        if (op1 < 8 && (o2 & 8) && n == 15) {
            static const char* const x[8] = {"sxth", "uxth", 0, 0, "sxtb", "uxtb", 0, 0};
            if (!x[op1]) return bad;
            if (!(o2 & 3)) return fmt("%s.w %s, %s", x[op1], R[d], R[m]);
            return fmt("%s.w %s, %s, ror #%u", x[op1], R[d], R[m], (o2 & 3) * 8);
        }
        static const char* const rv[4] = {"rev.w", "rev16.w", "rbit", "revsh.w"};
        if (op1 == 9 && (o2 & 12) == 8) return fmt("%s %s, %s", rv[o2 & 3], R[d], R[m]);
        if (op1 == 11 && o2 == 8) return fmt("clz %s, %s", R[d], R[m]);
        return bad;
    }
    const uint32_t k = h1 >> 4 & 7, o2 = h2 >> 4 & 15;
    if (!(op2 & 8)) {
        if (k || o2 > 1) return bad;
        if (o2) return fmt("mls %s, %s, %s, %s", R[d], R[n], R[m], R[t]);
        if (t == 15) return fmt("mul.w %s, %s, %s", R[d], R[n], R[m]);
        return fmt("mla %s, %s, %s, %s", R[d], R[n], R[m], R[t]);
    }
    if ((k == 1 || k == 3) && o2 == 15) return fmt("%s %s, %s, %s", k == 1 ? "sdiv" : "udiv", R[d], R[n], R[m]);
    static const char* const lm[8] = {"smull", 0, "umull", 0, "smlal", 0, "umlal", 0};
    if (lm[k] && o2 == 0) return fmt("%s %s, %s, %s, %s", lm[k], R[t], R[d], R[n], R[m]);
    return bad;
}

}  // namespace

std::string disassemble(uint32_t addr, uint16_t hw1, uint16_t hw2, int& size) {
    size = (hw1 >> 11) >= 0x1D ? 4 : 2;
    return size == 2 ? thumb16(addr, hw1) : thumb32(addr, hw1, hw2);
}

}  // namespace m3
