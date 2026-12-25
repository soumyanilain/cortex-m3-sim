// SysTick and CMSDK timer interrupts. Only counts are printed, because QEMU's
// clock follows host time and cannot be compared cycle for cycle.
#include "../firmware/startup.h"
static volatile uint32_t ticks, hits;
void systick_handler(void) { ticks++; }
void timer0_handler(void) { REG(0x4000000C) = 1; hits++; }
int main(void) {
    REG(0xE000E014) = 25000 - 1; REG(0xE000E018) = 0; REG(0xE000E010) = 7;       // 1 kHz
    REG(0x40000008) = 125000 - 1; REG(0x40000000) = 9; REG(0xE000E100) = 1 << 8;  // 200 Hz
    while (ticks < 100) __asm__ volatile("wfi");
    put(hits >= 19 && hits <= 21 ? "timer ok\n" : "timer wrong\n");
    return 0;
}
