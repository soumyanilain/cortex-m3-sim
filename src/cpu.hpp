// ARMv7-M (Cortex-M3) processor core: Thumb-2 execution, exceptions, NVIC,
// SysTick and the memory protection unit.
#pragma once
#include <array>
#include <cstdint>

#include "bus.hpp"

namespace m3 {

// Exception numbers, as they appear in IPSR.
enum Exc : int {
    kReset = 1, kNMI = 2, kHardFault = 3, kMemManage = 4, kBusFault = 5, kUsageFault = 6,
    kSVCall = 11, kDebugMon = 12, kPendSV = 14, kSysTick = 15, kIrq0 = 16,
};
constexpr int kNumIrq = 32;
constexpr int kNumExc = kIrq0 + kNumIrq;

// Bits in the Configurable Fault Status Register.
namespace cfsr {
constexpr uint32_t IACCVIOL = 1u << 0, DACCVIOL = 1u << 1, MUNSTKERR = 1u << 3, MSTKERR = 1u << 4,
                   MMARVALID = 1u << 7, IBUSERR = 1u << 8, PRECISERR = 1u << 9, UNSTKERR = 1u << 11,
                   STKERR = 1u << 12, BFARVALID = 1u << 15, UNDEFINSTR = 1u << 16,
                   INVSTATE = 1u << 17, INVPC = 1u << 18, NOCP = 1u << 19, UNALIGNED = 1u << 24,
                   DIVBYZERO = 1u << 25;
}

enum class Stop { None, Breakpoint, Lockup, Exit };

class Cpu {
public:
    explicit Cpu(Bus& bus) : bus_(bus) { reset(); }

    void reset();              // load SP and PC from the vector table, like silicon does
    uint32_t step();           // run one instruction (or take one exception); returns cycles used
    uint32_t run(uint32_t cycles);  // run until the budget is spent or the core stops

    // ---- state the debugger and tests look at ----
    uint32_t reg(int i) const { return r_[i]; }
    void set_reg(int i, uint32_t v);
    uint32_t xpsr() const;
    void set_xpsr(uint32_t v);
    uint32_t msp() const { return using_psp() ? sp_bank_[0] : r_[13]; }
    uint32_t psp() const { return using_psp() ? r_[13] : sp_bank_[1]; }
    uint32_t primask() const { return primask_; }
    uint32_t basepri() const { return basepri_; }
    uint32_t control() const { return control_; }
    int ipsr() const { return ipsr_; }
    bool sleeping() const { return sleeping_; }
    uint64_t cycles() const { return cycles_; }
    uint64_t instructions() const { return instructions_; }
    uint64_t exceptions_taken() const { return exc_taken_; }
    uint64_t tail_chains() const { return tail_chains_; }
    uint32_t fault_status() const { return cfsr_; }
    Stop stop_reason() const { return stop_; }
    void clear_stop() { stop_ = Stop::None; }
    int exit_code() const { return exit_code_; }
    bool pending(int exc) const { return pending_[exc]; }
    bool active(int exc) const { return active_[exc]; }

    // Interrupt line from a peripheral.
    void set_irq(int irq, bool level);

    // Memory access as the debugger sees it: no MPU, no faults.
    bool debug_read(uint32_t addr, uint32_t size, uint32_t& out);
    bool debug_write(uint32_t addr, uint32_t size, uint32_t value);

    // Semihosting console output (BKPT 0xAB) goes here.
    std::function<void(char)> on_semihost_char;

private:
    // ---- execution ----
    void execute16(uint32_t op);
    void execute32(uint32_t hw1, uint32_t hw2);
    void exec_ldm_stm(uint32_t hw1, uint32_t hw2);
    void exec_dual_excl_tb(uint32_t hw1, uint32_t hw2);
    void exec_dp_imm(uint32_t hw1, uint32_t hw2);
    void exec_plain_imm(uint32_t hw1, uint32_t hw2);
    void exec_branch_misc(uint32_t hw1, uint32_t hw2);
    void exec_load_store(uint32_t hw1, uint32_t hw2);
    void exec_dp_reg(uint32_t hw1, uint32_t hw2);
    void exec_mul(uint32_t hw1, uint32_t hw2);
    void exec_long_mul_div(uint32_t hw1, uint32_t hw2);
    void data_op(uint32_t op, bool s, uint32_t rn, uint32_t rd, uint32_t b, bool shifter_carry);
    void semihost();

    bool cond(uint32_t c) const;
    bool in_it() const { return it_ != 0; }
    void it_advance() { it_ = (it_ & 7) ? ((it_ & 0xE0) | ((it_ << 1) & 0x1F)) : 0; }

    // The PC reads as the address of the current instruction + 4.
    uint32_t get(uint32_t i) const { return i == 15 ? pc_ + 4 : r_[i]; }
    void branch(uint32_t addr) { next_pc_ = addr & ~1u; cost_ += 2; }
    void bx(uint32_t addr);        // interworking branch; also triggers exception return
    void write_reg(uint32_t i, uint32_t v) {
        if (i == 15) branch(v); else r_[i] = i == 13 ? (v & ~3u) : v;
    }
    void set_nz(uint32_t v) { n_ = v >> 31; z_ = v == 0; }
    uint32_t add_with_carry(uint32_t a, uint32_t b, uint32_t c, bool set);

    // ---- memory, with MPU checks and fault generation ----
    bool load(uint32_t addr, uint32_t size, uint32_t& out);
    bool store(uint32_t addr, uint32_t size, uint32_t value);
    bool load_aligned(uint32_t addr, uint32_t& out);
    bool store_aligned(uint32_t addr, uint32_t value);
    bool fetch16(uint32_t addr, uint32_t& out);
    bool mpu_allows(uint32_t addr, bool write, bool exec, bool privileged) const;
    bool privileged() const { return ipsr_ != 0 || !(control_ & 1); }

    // ---- exceptions ----
    void fault(int exc, uint32_t status);
    void undefined() { fault(kUsageFault, cfsr::UNDEFINSTR); }
    void pend(int exc) { pending_[exc] = true; check_exc_ = true; }
    void pend_sync(int exc);               // synchronous exception; escalates to HardFault
    int group_priority(int exc) const;
    int execution_priority() const;
    int highest_pending(int& prio) const;  // 0 if none
    bool take_pending();
    void enter_exception(int exc, uint32_t exc_return);
    bool push_frame();
    void exception_return(uint32_t exc_return);
    void vector_to(int exc, uint32_t lr);
    void idle();

    // ---- stack pointer banking ----
    bool using_psp() const { return (control_ & 2) && ipsr_ == 0; }
    void switch_sp(bool to_psp, bool from_psp) {
        if (to_psp == from_psp) return;
        sp_bank_[from_psp] = r_[13];
        r_[13] = sp_bank_[to_psp];
    }

    // ---- system control space (0xE000E000) ----
    bool scs_read(uint32_t addr, uint32_t& out);
    bool scs_write(uint32_t addr, uint32_t value, uint32_t mask);
    void advance(uint32_t cycles);

    Bus& bus_;
    std::array<uint32_t, 16> r_{};
    uint32_t sp_bank_[2]{};  // the stack pointer that is not live: [0]=MSP, [1]=PSP
    bool n_ = false, z_ = false, c_ = false, v_ = false, q_ = false;
    uint32_t it_ = 0;
    int ipsr_ = 0;
    uint32_t primask_ = 0, faultmask_ = 0, basepri_ = 0, control_ = 0;

    uint32_t pc_ = 0, next_pc_ = 0, cost_ = 0;
    uint32_t idle_limit_ = 1u << 30;
    bool bad_state_ = false, unprivileged_access_ = false, reset_request_ = false;
    bool faulted_ = false, returning_ = false, check_exc_ = false, sleeping_ = false;
    bool event_ = false;
    uint32_t exc_return_ = 0;
    bool exclusive_ = false;

    bool pending_[kNumExc]{}, active_[kNumExc]{}, enabled_[kNumExc]{}, level_[kNumExc]{};
    uint8_t prio_[kNumExc]{};

    uint32_t vtor_ = 0, aircr_prigroup_ = 0, scr_ = 0, ccr_ = 0x200, shcsr_en_ = 0;
    uint32_t cfsr_ = 0, hfsr_ = 0, mmfar_ = 0, bfar_ = 0;
    uint32_t syst_ctrl_ = 0, syst_load_ = 0, syst_val_ = 0;
    uint32_t mpu_ctrl_ = 0, mpu_rnr_ = 0, mpu_rbar_[8]{}, mpu_rasr_[8]{};
    uint32_t demcr_ = 0, dwt_ctrl_ = 0, dwt_base_ = 0;

    uint64_t cycles_ = 0, instructions_ = 0, exc_taken_ = 0, tail_chains_ = 0;
    Stop stop_ = Stop::None;
    int exit_code_ = 0;
};

}  // namespace m3
