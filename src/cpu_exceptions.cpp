// Exceptions, NVIC priorities, MPU checks, memory access and the System Control Space.
#include "cpu.hpp"

namespace m3 {

namespace {
constexpr uint32_t kPrioMask = 0xE0;  // 3 implemented priority bits, as on the MPS2 AN385
constexpr uint32_t HFSR_FORCED = 1u << 30, HFSR_VECTTBL = 1u << 1;
constexpr uint32_t CCR_UNALIGN_TRP = 1u << 3;
constexpr uint32_t SYST_ENABLE = 1, SYST_TICKINT = 2, SYST_COUNTFLAG = 1u << 16;
}  // namespace

void Cpu::reset() {
    r_.fill(0);
    sp_bank_[0] = sp_bank_[1] = 0;
    n_ = z_ = c_ = v_ = q_ = false;
    it_ = 0;
    ipsr_ = 0;
    primask_ = faultmask_ = basepri_ = control_ = 0;
    faulted_ = returning_ = check_exc_ = sleeping_ = event_ = exclusive_ = false;
    bad_state_ = unprivileged_access_ = reset_request_ = false;
    for (int i = 0; i < kNumExc; i++) {
        pending_[i] = active_[i] = level_[i] = false;
        prio_[i] = 0;
        enabled_[i] = i == kNMI || i == kHardFault || i == kSVCall || i == kPendSV || i == kSysTick;
    }
    vtor_ = aircr_prigroup_ = scr_ = shcsr_en_ = cfsr_ = hfsr_ = mmfar_ = bfar_ = 0;
    ccr_ = 0x200;  // STKALIGN: exception frames are 8-byte aligned
    syst_ctrl_ = syst_load_ = syst_val_ = 0;
    mpu_ctrl_ = mpu_rnr_ = 0;
    for (int i = 0; i < 8; i++) mpu_rbar_[i] = mpu_rasr_[i] = 0;
    demcr_ = dwt_ctrl_ = dwt_base_ = 0;
    cycles_ = instructions_ = exc_taken_ = tail_chains_ = 0;
    stop_ = Stop::None;
    exit_code_ = 0;

    uint32_t sp = 0, pc = 0;
    bus_.read(0, 4, sp);
    bus_.read(4, 4, pc);
    r_[13] = sp & ~3u;
    r_[14] = 0xFFFFFFFF;
    r_[15] = pc_ = pc & ~1u;
}

// ---------------------------------------------------------------- priorities

int Cpu::group_priority(int exc) const {
    if (exc == kReset) return -3;
    if (exc == kNMI) return -2;
    if (exc == kHardFault) return -1;
    return prio_[exc] & ~((2u << aircr_prigroup_) - 1);
}

// The priority the CPU is running at right now. Only something strictly
// more urgent (numerically lower) may preempt it.
int Cpu::execution_priority() const {
    int p = 256;
    for (int e = 1; e < kNumExc; e++)
        if (active_[e]) p = std::min(p, group_priority(e));
    if (basepri_) p = std::min<int>(p, basepri_ & ~((2u << aircr_prigroup_) - 1));
    if (primask_) p = std::min(p, 0);
    if (faultmask_) p = std::min(p, -1);
    return p;
}

int Cpu::highest_pending(int& best) const {
    int exc = 0;
    best = 257;
    for (int e = 2; e < kNumExc; e++) {
        if (!pending_[e] || !enabled_[e]) continue;
        const int p = e <= kHardFault ? group_priority(e) : prio_[e];
        if (p < best) best = p, exc = e;  // ties go to the lower exception number
    }
    return exc;
}

void Cpu::set_irq(int irq, bool level) {
    const int e = kIrq0 + irq;
    if (level && !level_[e]) pend(e);
    level_[e] = level;
}

// ------------------------------------------------------------- taking faults

void Cpu::pend_sync(int exc) {
    const int running = execution_priority();
    if (exc != kHardFault && (!enabled_[exc] || group_priority(exc) >= running)) {
        hfsr_ |= HFSR_FORCED;  // the proper handler cannot run, so it becomes a HardFault
        exc = kHardFault;
    }
    if (exc == kHardFault && running <= -1) {
        stop_ = Stop::Lockup;  // a fault inside the HardFault handler: real silicon locks up
        return;
    }
    pend(exc);
}

void Cpu::fault(int exc, uint32_t status) {
    cfsr_ |= status;
    faulted_ = true;
    pend_sync(exc);
}

// ------------------------------------------------- exception entry and return

// Hardware pushes r0-r3, r12, lr, the return address and xPSR.
bool Cpu::push_frame() {
    const bool align = (ccr_ & 0x200) && (r_[13] & 4);
    const uint32_t sp = (r_[13] - 0x20) & ~(ccr_ & 0x200 ? 4u : 0u);
    const uint32_t frame[8] = {r_[0], r_[1], r_[2],  r_[3],
                               r_[12], r_[14], pc_, xpsr() | (align ? 1u << 9 : 0)};
    r_[13] = sp;
    for (uint32_t i = 0; i < 8; i++) {
        const uint32_t a = sp + 4 * i;
        if (!mpu_allows(a, true, false, privileged())) {
            cfsr_ |= cfsr::MSTKERR;
            pend_sync(kMemManage);
            return false;
        }
        if (!bus_.write(a, 4, frame[i])) {
            cfsr_ |= cfsr::STKERR;
            pend_sync(kBusFault);
            return false;
        }
    }
    return true;
}

bool Cpu::take_pending() {
    check_exc_ = false;
    int prio;
    int exc = highest_pending(prio);
    if (!exc || group_priority(exc) >= execution_priority()) return false;

    const uint32_t lr = ipsr_ ? 0xFFFFFFF1u : using_psp() ? 0xFFFFFFFDu : 0xFFFFFFF9u;
    // A stacking fault raises a second exception; whichever is more urgent runs first.
    if (!push_frame()) {
        if (stop_ != Stop::None) return true;
        exc = highest_pending(prio);
    }
    vector_to(exc, lr);
    cost_ = 12;
    return true;
}

void Cpu::vector_to(int exc, uint32_t lr) {
    const bool was_psp = using_psp();
    ipsr_ = exc;
    control_ &= ~2u;
    switch_sp(false, was_psp);
    r_[14] = lr;
    pending_[exc] = false;
    active_[exc] = true;
    it_ = 0;
    exclusive_ = false;
    event_ = true;
    sleeping_ = false;
    exc_taken_++;
    check_exc_ = true;
    uint32_t vec = 0;
    if (!bus_.read(vtor_ + 4 * exc, 4, vec)) {
        hfsr_ |= HFSR_VECTTBL;
        stop_ = Stop::Lockup;
    }
    pc_ = vec & ~1u;
    bad_state_ = !(vec & 1);
}

void Cpu::exception_return(uint32_t ret) {
    const int exc = ipsr_;
    const uint32_t kind = ret & 0xF;
    active_[exc] = false;
    if (exc != kNMI) faultmask_ = 0;
    if (level_[exc]) pending_[exc] = true;  // line still asserted: the interrupt fires again
    check_exc_ = true;
    event_ = true;

    if ((ret & 0x0FFFFFF0) != 0x0FFFFFF0 || (kind != 0x1 && kind != 0x9 && kind != 0xD)) {
        cfsr_ |= cfsr::INVPC;
        pend_sync(kUsageFault);
    }

    // Tail-chaining: if another exception is waiting, go straight to it. The
    // frame already on the stack is still valid, so popping and re-pushing it
    // would be wasted work.
    auto tail_chain = [&] {
        int prio;
        const int next = highest_pending(prio);
        if (!next || group_priority(next) >= execution_priority()) return false;
        tail_chains_++;
        vector_to(next, ret);
        cost_ = 6;
        return true;
    };
    if (stop_ != Stop::None || tail_chain()) return;

    const bool to_psp = kind == 0xD;
    const uint32_t sp = to_psp ? sp_bank_[1] : r_[13];
    uint32_t f[8];
    const bool priv = kind == 0x1 || !(control_ & 1);
    for (uint32_t i = 0; i < 8; i++) {
        const bool ok_mpu = mpu_allows(sp + 4 * i, false, false, priv);
        if (!ok_mpu || !bus_.read(sp + 4 * i, 4, f[i])) {
            cfsr_ |= ok_mpu ? cfsr::UNSTKERR : cfsr::MUNSTKERR;
            pend_sync(ok_mpu ? kBusFault : kMemManage);
            if (stop_ == Stop::None) tail_chain();
            return;
        }
    }
    const uint32_t new_sp = (sp + 0x20) | (f[7] & (1u << 9) ? 4u : 0u);
    if (to_psp) {
        sp_bank_[1] = new_sp;
        control_ |= 2;
        ipsr_ = 0;
        switch_sp(true, false);
    } else {
        r_[13] = new_sp;
        ipsr_ = kind == 0x1 ? static_cast<int>(f[7] & 0x1FF) : 0;
    }
    for (int i = 0; i < 4; i++) r_[i] = f[i];
    r_[12] = f[4];
    r_[14] = f[5];
    pc_ = f[6] & ~1u;
    n_ = f[7] >> 31; z_ = f[7] >> 30 & 1; c_ = f[7] >> 29 & 1; v_ = f[7] >> 28 & 1; q_ = f[7] >> 27 & 1;
    it_ = ((f[7] >> 25) & 3) | ((f[7] >> 8) & 0xFC);
    bad_state_ = !(f[7] >> 24 & 1);
    cost_ = 12;
}

// ------------------------------------------------------------------ MPU

// PMSAv7: eight regions, the highest-numbered match wins, each region splits
// into eight sub-regions that can be switched off one by one.
bool Cpu::mpu_allows(uint32_t addr, bool write, bool exec, bool priv) const {
    const bool device = (addr >> 29) == 2 || (addr >> 29) >= 5;  // peripherals never execute
    const bool default_ok = !(exec && device);
    if (!(mpu_ctrl_ & 1) || (addr >> 20) == 0xE00) return default_ok;
    const bool hard = ipsr_ == kHardFault || ipsr_ == kNMI || faultmask_;
    if (hard && !(mpu_ctrl_ & 2)) return default_ok;

    for (int i = 7; i >= 0; i--) {
        const uint32_t rasr = mpu_rasr_[i];
        if (!(rasr & 1)) continue;
        const uint32_t bits = ((rasr >> 1) & 31) + 1;  // region is 2^bits bytes
        const uint32_t mask = bits >= 32 ? 0xFFFFFFFFu : (1u << bits) - 1;
        if ((addr & ~mask) != (mpu_rbar_[i] & ~mask & ~31u)) continue;
        if (bits >= 8 && (rasr >> (8 + ((addr & mask) >> (bits - 3))) & 1)) continue;
        if (exec && ((rasr >> 28) & 1)) return false;
        switch ((rasr >> 24) & 7) {
            case 1: return priv;
            case 2: return priv || !write;
            case 3: return true;
            case 5: return priv && !write;
            case 6: case 7: return !write;
            default: return false;
        }
    }
    return priv && (mpu_ctrl_ & 4) && default_ok;
}

// --------------------------------------------------------------- memory access

bool Cpu::load(uint32_t addr, uint32_t size, uint32_t& out) {
    cost_++;
    if ((addr & (size - 1)) && (ccr_ & CCR_UNALIGN_TRP)) {
        fault(kUsageFault, cfsr::UNALIGNED);
        return false;
    }
    const bool priv = privileged() && !unprivileged_access_;
    if ((addr >> 20) == 0xE00) {
        uint32_t w = 0;
        if (priv && scs_read(addr & ~3u, w)) {
            out = size == 4 ? w : (w >> ((addr & 3) * 8)) & ((1u << (size * 8)) - 1);
            return true;
        }
        bfar_ = addr;
        fault(kBusFault, cfsr::PRECISERR | cfsr::BFARVALID);
        return false;
    }
    if (mpu_ctrl_ & 1) {
        for (uint32_t a : {addr, addr + size - 1}) {
            if (mpu_allows(a, false, false, priv)) continue;
            mmfar_ = a;
            fault(kMemManage, cfsr::DACCVIOL | cfsr::MMARVALID);
            return false;
        }
    }
    if (bus_.read(addr, size, out)) return true;
    bfar_ = addr;
    fault(kBusFault, cfsr::PRECISERR | cfsr::BFARVALID);
    return false;
}

bool Cpu::store(uint32_t addr, uint32_t size, uint32_t value) {
    cost_++;
    if ((addr & (size - 1)) && (ccr_ & CCR_UNALIGN_TRP)) {
        fault(kUsageFault, cfsr::UNALIGNED);
        return false;
    }
    const bool priv = privileged() && !unprivileged_access_;
    if ((addr >> 20) == 0xE00) {
        const uint32_t shift = (addr & 3) * 8;
        const uint32_t mask = (size == 4 ? 0xFFFFFFFFu : (1u << (size * 8)) - 1) << shift;
        if (priv && scs_write(addr & ~3u, value << shift, mask)) return true;
        bfar_ = addr;
        fault(kBusFault, cfsr::PRECISERR | cfsr::BFARVALID);
        return false;
    }
    if (mpu_ctrl_ & 1) {
        for (uint32_t a : {addr, addr + size - 1}) {
            if (mpu_allows(a, true, false, priv)) continue;
            mmfar_ = a;
            fault(kMemManage, cfsr::DACCVIOL | cfsr::MMARVALID);
            return false;
        }
    }
    if (bus_.write(addr, size, value)) return true;
    bfar_ = addr;
    fault(kBusFault, cfsr::PRECISERR | cfsr::BFARVALID);
    return false;
}

// LDM, LDRD, LDREX and friends always need word alignment.
bool Cpu::load_aligned(uint32_t addr, uint32_t& out) {
    if (addr & 3) return fault(kUsageFault, cfsr::UNALIGNED), false;
    return load(addr, 4, out);
}
bool Cpu::store_aligned(uint32_t addr, uint32_t value) {
    if (addr & 3) return fault(kUsageFault, cfsr::UNALIGNED), false;
    return store(addr, 4, value);
}

bool Cpu::fetch16(uint32_t addr, uint32_t& out) {
    if (!mpu_allows(addr, false, true, privileged())) return fault(kMemManage, cfsr::IACCVIOL), false;
    if (const uint8_t* p = bus_.ram(addr, 2)) {
        out = p[0] | (p[1] << 8);
        return true;
    }
    return fault(kBusFault, cfsr::IBUSERR), false;
}

bool Cpu::debug_read(uint32_t addr, uint32_t size, uint32_t& out) {
    if ((addr >> 20) == 0xE00) {
        uint32_t w = 0;
        const uint32_t saved = syst_ctrl_;
        if (!scs_read(addr & ~3u, w)) return false;
        syst_ctrl_ = saved;  // a debugger peek must not clear COUNTFLAG
        out = size == 4 ? w : (w >> ((addr & 3) * 8)) & ((1u << (size * 8)) - 1);
        return true;
    }
    out = 0;
    const uint8_t* p = bus_.ram(addr, size);
    if (!p) return false;  // never read device registers behind the program's back
    std::memcpy(&out, p, size);
    return true;
}

bool Cpu::debug_write(uint32_t addr, uint32_t size, uint32_t value) {
    uint8_t* p = bus_.ram(addr, size);
    if (!p) return false;
    std::memcpy(p, &value, size);
    return true;
}

// ---------------------------------------------------------- time and SysTick

void Cpu::advance(uint32_t cycles) {
    cycles_ += cycles;
    if (syst_ctrl_ & SYST_ENABLE) {
        uint32_t left = cycles;
        while (left) {
            if (syst_val_ == 0) {
                syst_val_ = syst_load_;
                left--;
                if (!syst_load_) break;
                continue;
            }
            const uint32_t d = std::min(left, syst_val_);
            syst_val_ -= d;
            left -= d;
            if (syst_val_ == 0) {
                syst_ctrl_ |= SYST_COUNTFLAG;
                if (syst_ctrl_ & SYST_TICKINT) pend(kSysTick);
            }
        }
    }
    bus_.tick(cycles);
}

// WFI: jump straight to the next event instead of spinning through idle cycles.
void Cpu::idle() {
    int prio;
    const int exc = highest_pending(prio);
    if (exc) {
        // PRIMASK stops the handler from running but does not stop the wake-up.
        const uint32_t saved = primask_;
        primask_ = 0;
        const bool wakes = group_priority(exc) < execution_priority();
        primask_ = saved;
        if (wakes) {
            sleeping_ = false;
            cost_ = 1;
            return;
        }
    }
    uint64_t skip = std::min<uint64_t>(bus_.next_event(), idle_limit_);
    if ((syst_ctrl_ & SYST_ENABLE) && syst_load_)
        skip = std::min<uint64_t>(skip, syst_val_ ? syst_val_ : syst_load_ + 1);
    cost_ = std::max<uint32_t>(1, static_cast<uint32_t>(skip));
}

// ------------------------------------------------------ System Control Space

bool Cpu::scs_read(uint32_t a, uint32_t& out) {
    out = 0;
    auto bits = [&](const bool* flags, uint32_t word) {
        uint32_t v = 0;
        for (uint32_t i = 0; i < 32; i++)
            if (word * 32 + i < kNumIrq && flags[kIrq0 + word * 32 + i]) v |= 1u << i;
        return v;
    };
    auto prio4 = [&](int first) {
        uint32_t v = 0;
        for (int i = 0; i < 4; i++) v |= uint32_t(prio_[first + i]) << (8 * i);
        return v;
    };
    if (a >= 0xE000E100 && a < 0xE000E140) return out = bits(enabled_, (a - 0xE000E100) / 4), true;
    if (a >= 0xE000E180 && a < 0xE000E1C0) return out = bits(enabled_, (a - 0xE000E180) / 4), true;
    if (a >= 0xE000E200 && a < 0xE000E240) return out = bits(pending_, (a - 0xE000E200) / 4), true;
    if (a >= 0xE000E280 && a < 0xE000E2C0) return out = bits(pending_, (a - 0xE000E280) / 4), true;
    if (a >= 0xE000E300 && a < 0xE000E340) return out = bits(active_, (a - 0xE000E300) / 4), true;
    if (a >= 0xE000E400 && a < 0xE000E400 + kNumIrq) return out = prio4(kIrq0 + (a - 0xE000E400)), true;
    switch (a) {
        case 0xE0001000: out = dwt_ctrl_; break;
        case 0xE0001004: out = dwt_ctrl_ & 1 ? uint32_t(cycles_) - dwt_base_ : dwt_base_; break;
        case 0xE000E004: out = (kNumIrq - 1) / 32; break;
        case 0xE000E010: out = syst_ctrl_; syst_ctrl_ &= ~SYST_COUNTFLAG; break;
        case 0xE000E014: out = syst_load_; break;
        case 0xE000E018: out = syst_val_; break;
        case 0xE000ED00: out = 0x412FC231; break;  // CPUID: Cortex-M3 r2p1
        case 0xE000ED04: {
            int p;
            out = ipsr_ | (highest_pending(p) << 12) | (pending_[kSysTick] << 26) |
                  (pending_[kPendSV] << 28);
            break;
        }
        case 0xE000ED08: out = vtor_; break;
        case 0xE000ED0C: out = 0xFA050000 | (aircr_prigroup_ << 8); break;
        case 0xE000ED10: out = scr_; break;
        case 0xE000ED14: out = ccr_; break;
        case 0xE000ED18: out = prio4(4); break;
        case 0xE000ED1C: out = prio4(8); break;
        case 0xE000ED20: out = prio4(12); break;
        case 0xE000ED24:
            out = shcsr_en_ | active_[4] | (active_[5] << 1) | (active_[6] << 3) |
                  (active_[11] << 7) | (active_[14] << 10) | (active_[15] << 11);
            break;
        case 0xE000ED28: out = cfsr_; break;
        case 0xE000ED2C: out = hfsr_; break;
        case 0xE000ED34: out = mmfar_; break;
        case 0xE000ED38: out = bfar_; break;
        case 0xE000ED90: out = 8 << 8; break;  // MPU_TYPE: eight regions
        case 0xE000ED94: out = mpu_ctrl_; break;
        case 0xE000ED98: out = mpu_rnr_; break;
        case 0xE000ED9C: case 0xE000EDA4: case 0xE000EDAC: case 0xE000EDB4:
            out = mpu_rbar_[mpu_rnr_] | mpu_rnr_; break;
        case 0xE000EDA0: case 0xE000EDA8: case 0xE000EDB0: case 0xE000EDB8:
            out = mpu_rasr_[mpu_rnr_]; break;
        case 0xE000EDFC: out = demcr_; break;
        default: break;  // everything else reads as zero
    }
    return true;
}

bool Cpu::scs_write(uint32_t a, uint32_t v, uint32_t mask) {
    auto each_irq = [&](uint32_t base, auto fn) {
        const uint32_t word = (a - base) / 4;
        for (uint32_t i = 0; i < 32; i++)
            if ((v & mask) >> i & 1 && word * 32 + i < kNumIrq) fn(kIrq0 + word * 32 + i);
        check_exc_ = true;
    };
    auto set_prio4 = [&](int first) {
        for (int i = 0; i < 4; i++)
            if (mask >> (8 * i) & 1) prio_[first + i] = (v >> (8 * i)) & kPrioMask;
        check_exc_ = true;
    };
    if (a >= 0xE000E100 && a < 0xE000E140) return each_irq(0xE000E100, [&](int e) { enabled_[e] = true; }), true;
    if (a >= 0xE000E180 && a < 0xE000E1C0) return each_irq(0xE000E180, [&](int e) { enabled_[e] = false; }), true;
    if (a >= 0xE000E200 && a < 0xE000E240) return each_irq(0xE000E200, [&](int e) { pending_[e] = true; }), true;
    if (a >= 0xE000E280 && a < 0xE000E2C0) return each_irq(0xE000E280, [&](int e) { pending_[e] = level_[e] && !active_[e]; }), true;
    if (a >= 0xE000E400 && a < 0xE000E400 + kNumIrq) return set_prio4(kIrq0 + (a - 0xE000E400)), true;
    switch (a) {
        case 0xE0001000: {
            const bool on = v & 1, was = dwt_ctrl_ & 1;
            if (on != was) dwt_base_ = uint32_t(cycles_) - dwt_base_;  // offset <-> frozen count
            dwt_ctrl_ = v & 1;
            break;
        }
        case 0xE0001004: dwt_base_ = dwt_ctrl_ & 1 ? uint32_t(cycles_) - v : v; break;
        case 0xE000E010: syst_ctrl_ = (syst_ctrl_ & SYST_COUNTFLAG) | (v & 7); break;
        case 0xE000E014: syst_load_ = v & 0xFFFFFF; break;
        case 0xE000E018: syst_val_ = 0; syst_ctrl_ &= ~SYST_COUNTFLAG; break;
        case 0xE000ED04:
            if (v >> 31) pending_[kNMI] = true;
            if (v >> 28 & 1) pending_[kPendSV] = true;
            if (v >> 27 & 1) pending_[kPendSV] = false;
            if (v >> 26 & 1) pending_[kSysTick] = true;
            if (v >> 25 & 1) pending_[kSysTick] = false;
            check_exc_ = true;
            break;
        case 0xE000ED08: vtor_ = v & 0xFFFFFF80; break;
        case 0xE000ED0C:
            if (v >> 16 != 0x05FA) break;  // writes without the key are ignored
            aircr_prigroup_ = (v >> 8) & 7;
            if (v & 4) reset_request_ = true;
            check_exc_ = true;
            break;
        case 0xE000ED10: scr_ = v & 0x16; break;
        case 0xE000ED14: ccr_ = v & 0x31B; break;
        case 0xE000ED18: set_prio4(4); break;
        case 0xE000ED1C: set_prio4(8); break;
        case 0xE000ED20: set_prio4(12); break;
        case 0xE000ED24:
            shcsr_en_ = v & 0x70000;
            enabled_[kMemManage] = v >> 16 & 1;
            enabled_[kBusFault] = v >> 17 & 1;
            enabled_[kUsageFault] = v >> 18 & 1;
            break;
        case 0xE000ED28: cfsr_ &= ~(v & mask); break;  // write 1 to clear
        case 0xE000ED2C: hfsr_ &= ~v; break;
        case 0xE000ED34: mmfar_ = v; break;
        case 0xE000ED38: bfar_ = v; break;
        case 0xE000ED94: mpu_ctrl_ = v & 7; break;
        case 0xE000ED98: mpu_rnr_ = v & 7; break;
        case 0xE000ED9C: case 0xE000EDA4: case 0xE000EDAC: case 0xE000EDB4:
            if (v & 0x10) mpu_rnr_ = v & 7;  // VALID: select the region in the same write
            mpu_rbar_[mpu_rnr_] = v & ~31u;
            break;
        case 0xE000EDA0: case 0xE000EDA8: case 0xE000EDB0: case 0xE000EDB8:
            mpu_rasr_[mpu_rnr_] = v;
            break;
        case 0xE000EDFC: demcr_ = v; break;
        case 0xE000EF00:
            if ((v & 0x1FF) < kNumIrq) pend(kIrq0 + (v & 0x1FF));
            break;
        default: break;
    }
    return true;
}

}  // namespace m3
