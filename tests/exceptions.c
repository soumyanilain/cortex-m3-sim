// Exception model test: priorities, preemption, tail-chaining, masking, faults
// and the MPU. Prints a log that must be identical on QEMU and this simulator.
#include "../firmware/startup.h"

#define ICSR   REG(0xE000ED04)
#define SHPR2  REG(0xE000ED1C)
#define SHPR3  REG(0xE000ED20)
#define SHCSR  REG(0xE000ED24)
#define CFSR   REG(0xE000ED28)
#define HFSR   REG(0xE000ED2C)
#define CCR    REG(0xE000ED14)
#define MMFAR  REG(0xE000ED34)
#define BFAR   REG(0xE000ED38)
#define ISER   REG(0xE000E100)
#define ISPR   REG(0xE000E200)
#define IPR0   REG(0xE000E400)
#define IPR2   REG(0xE000E408)
#define MPU_CTRL REG(0xE000ED94)
#define MPU_RNR  REG(0xE000ED98)
#define MPU_RBAR REG(0xE000ED9C)
#define MPU_RASR REG(0xE000EDA0)
#define TIMER0(o) REG(0x40000000 + (o))

static volatile int depth, ticks, timer_hits;
static volatile uint32_t skip;       // bytes a fault handler adds to the stacked PC

static void log_enter(const char *n) { for (int i = 0; i < depth; i++) put("  "); put("> "); put(n); put("\n"); depth++; }
static void log_exit(const char *n) { depth--; for (int i = 0; i < depth; i++) put("  "); put("< "); put(n); put("\n"); }

void irq2_handler(void) {            // low urgency; pends irq3 (higher) and PendSV (lowest)
    log_enter("irq2");
    ICSR = 1u << 28;
    ISPR = 1u << 3;
    __asm__ volatile("dsb\nisb");
    log_exit("irq2");
}
void irq3_handler(void) { log_enter("irq3"); log_exit("irq3"); }
void pendsv_handler(void) { log_enter("pendsv"); log_exit("pendsv"); }
void systick_handler(void) { ticks++; }
void timer0_handler(void) { TIMER0(0xC) = 1; timer_hits++; }

void svc_c(uint32_t *frame) {
    put("svc "); put_hex(((uint8_t *)frame[6])[-2]);
    put(" args "); put_hex(frame[0]); put(" "); put_hex(frame[1]); put("\n");
    frame[0] = frame[0] + frame[1];  // return value
}
__attribute__((naked)) void svc_handler(void) {
    __asm__ volatile("tst lr, #4\nite eq\nmrseq r0, msp\nmrsne r0, psp\nb svc_c");
}

void fault_c(uint32_t *frame, uint32_t exc_return) {
    uint32_t ipsr; __asm__ volatile("mrs %0, ipsr" : "=r"(ipsr));
    put("fault "); put_hex(ipsr); put(" cfsr "); put_hex(CFSR); put(" hfsr "); put_hex(HFSR & 0x40000000);
    if (CFSR & 0x80) { put(" mmfar "); put_hex(MMFAR); }
    if (CFSR & 0x8000) { put(" bfar "); put_hex(BFAR); }
    put(" lr "); put_hex(exc_return); put("\n");
    CFSR = 0xFFFFFFFF; HFSR = 0xFFFFFFFF;
    frame[7] |= 1u << 24;            // restore the Thumb bit after an INVSTATE fault
    if (skip == 0xFFFFFFFF) frame[6] = frame[5] & ~1u; else frame[6] += skip;
}
#define FAULT(name) __attribute__((naked)) void name(void) { \
    __asm__ volatile("tst lr, #4\nite eq\nmrseq r0, msp\nmrsne r0, psp\nmov r1, lr\nb fault_c"); }
FAULT(hardfault_handler) FAULT(memmanage_handler) FAULT(busfault_handler) FAULT(usagefault_handler)

static void irqs(void) { ISPR = 1u << 2; __asm__ volatile("dsb\nisb"); }

static void provoke_all(void) {
    put("undefined instruction: "); skip = 2; __asm__ volatile(".short 0xDE00");
    put("coprocessor: ");           skip = 4; __asm__ volatile(".short 0xEE00, 0x0A10");
    put("unmapped load: ");         skip = 4; __asm__ volatile("mov.w r3, #0x60000000\nldr.w r2, [r3]" ::: "r2", "r3");
    put("unmapped store: ");        skip = 4; __asm__ volatile("mov.w r3, #0x60000000\nstr.w r3, [r3, #8]" ::: "r3");
    put("unaligned ldm: ");         skip = 4; __asm__ volatile("mov.w r3, #0x20000000\nadds r3, #2\nldm.w r3, {r0, r1}" ::: "r0", "r1", "r3", "cc");
    put("no thumb bit: ");          skip = 0xFFFFFFFF; __asm__ volatile("mov.w r3, #0x100\nblx r3" ::: "r3", "lr");
    CCR |= 0x10;
    put("divide by zero: ");        skip = 4; __asm__ volatile("movs r3, #0\nudiv r2, r3, r3" ::: "r2", "r3", "cc");
    CCR &= ~0x10u;
}

int main(void) {
    IPR0 = 0x40u << 24 | 0x80u << 16;    // irq3 = 0x40 (urgent), irq2 = 0x80
    SHPR3 = 0xFFu << 16 | 0x20u << 24;   // PendSV lowest, SysTick 0x20
    ISER = 1u << 2 | 1u << 3;

    put("-- nesting: irq2 preempted by irq3, PendSV tail-chained\n"); irqs();

    put("-- BASEPRI 0x80 holds irq2 back\n");
    __asm__ volatile("msr basepri, %0" :: "r"(0x80));
    irqs(); put("masked\n");
    __asm__ volatile("msr basepri, %0\nisb" :: "r"(0));

    put("-- PRIMASK holds everything back\n");
    __asm__ volatile("cpsid i"); irqs(); put("masked\n"); __asm__ volatile("cpsie i\nisb");

    put("-- WFI wakes with PRIMASK set, but the handler waits\n");
    __asm__ volatile("cpsid i"); ISPR = 1u << 3; __asm__ volatile("wfi"); put("awake\n"); __asm__ volatile("cpsie i\nisb");

    put("-- SVC\n");
    register uint32_t a __asm__("r0") = 30; register uint32_t b __asm__("r1") = 12;
    __asm__ volatile("svc 7" : "+r"(a) : "r"(b)); uint32_t sum = a;
    put("returned "); put_hex(sum); put("\n");

    put("-- faults escalate to HardFault while their handlers are off\n"); provoke_all();
    SHCSR = 7u << 16;
    put("-- faults with their own handlers\n"); provoke_all();

    put("-- MPU\n");
    static uint32_t box[64] __attribute__((aligned(256)));
    MPU_RNR = 0; MPU_RBAR = 0; MPU_RASR = 3u << 24 | 31u << 1 | 1;                                    // 4 GB, full access
    MPU_RNR = 1; MPU_RBAR = (uint32_t)box; MPU_RASR = 1u << 28 | 6u << 24 | 0x80u << 8 | 7u << 1 | 1; // 256 B, read-only, last 1/8 off
    MPU_RNR = 2; MPU_RBAR = (uint32_t)&box[16]; MPU_RASR = 1u << 28 | 0u << 24 | 4u << 1 | 1;         // 32 B, no access
    MPU_CTRL = 5; __asm__ volatile("dsb\nisb");
    skip = 4;
    put("write to read-only: "); __asm__ volatile("str.w %0, [%0]" :: "r"(&box[0]));
    put("read inside guard:  "); __asm__ volatile("ldr.w r2, [%0]" :: "r"(&box[17]) : "r2");
    box[60] = 5;                          // sub-region is disabled, so region 0 applies
    put("disabled sub-region is writable: "); put_hex(box[60]); put("\n");
    put("execute from XN: "); skip = 0xFFFFFFFF; __asm__ volatile("blx %0" :: "r"((uint32_t)&box[0] | 1) : "lr");
    put("unprivileged thread cannot see the SCS: "); skip = 4;
    __asm__ volatile("mov.w r3, #1\nmsr control, r3\nisb\nldr r3, =0xE000ED00\nldr.w r2, [r3]" ::: "r2", "r3");
    put("\n");                            // stays unprivileged from here on

    return 0;
}
