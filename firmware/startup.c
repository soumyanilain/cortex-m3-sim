// Minimal bare-metal startup and semihosting output, shared by the test programs.
#include "startup.h"

extern uint32_t data_start, data_end, data_load, bss_start, bss_end, stack_top;
int main(void);

int semihost(int op, const void *arg) {
    register int r0 __asm__("r0") = op;
    register const void *r1 __asm__("r1") = arg;
    __asm__ volatile("bkpt 0xAB" : "+r"(r0) : "r"(r1) : "memory", "lr");
    return r0;
}
void put(const char *s) { semihost(0x04, s); }
void put_hex(uint32_t v) {
    char b[9];
    for (int i = 0; i < 8; i++) b[i] = "0123456789abcdef"[v >> (28 - 4 * i) & 15];
    b[8] = 0;
    put(b);
}
void quit(int code) {
    uint32_t block[2] = {0x20026, (uint32_t)code};
    semihost(0x20, block);
    for (;;) {}
}
void reset_handler(void) {
    for (uint32_t *s = &data_load, *d = &data_start; d < &data_end;) *d++ = *s++;
    for (uint32_t *d = &bss_start; d < &bss_end;) *d++ = 0;
    quit(main());
}
static void unexpected(void) { put("unexpected exception\n"); quit(99); }

#define WEAK __attribute__((weak, alias("unexpected")))
void nmi_handler(void) WEAK;      void hardfault_handler(void) WEAK;
void memmanage_handler(void) WEAK; void busfault_handler(void) WEAK;
void usagefault_handler(void) WEAK; void svc_handler(void) WEAK;
void pendsv_handler(void) WEAK;   void systick_handler(void) WEAK;
void irq2_handler(void) WEAK;     void irq3_handler(void) WEAK;
void timer0_handler(void) WEAK;

__attribute__((section(".vectors"), used)) static const void *const vectors[] = {
    &stack_top, reset_handler, nmi_handler, hardfault_handler, memmanage_handler, busfault_handler,
    usagefault_handler, 0, 0, 0, 0, svc_handler, 0, 0, pendsv_handler, systick_handler,
    unexpected, unexpected, irq2_handler, irq3_handler, unexpected, unexpected, unexpected, unexpected,
    timer0_handler, unexpected,
};
