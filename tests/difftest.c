// Runs thousands of random instructions and prints a hash of the machine state
// after each. The same binary runs on QEMU and on this simulator; the two
// outputs must be identical. Cases come from difftest_gen.py.
#include "../firmware/startup.h"

struct test_case { uint32_t seed; uint16_t code[4]; uint8_t halfwords, base, index, pad; };
extern const struct test_case cases[], cases_end[];
__asm__(".section .rodata\n.balign 4\n.global cases\ncases: .incbin \"build/cases.bin\"\n"
        ".global cases_end\ncases_end:\n.text\n");

// r[13] holds LR: SP is not under test.
struct ctx { uint32_t r[14]; uint32_t apsr; } ctx, out;
static uint32_t scratch[64];
__attribute__((aligned(16))) uint16_t slot[16];

void after(void);
// Load every register from ctx, jump to the slot in RAM, save every register to out.
__attribute__((naked)) static void run_case(void) {
    __asm__ volatile(
        "push {r4-r11, lr}\n"
        "ldr r1, =ctx\n"
        "ldr r2, [r1, #56]\n"
        "msr apsr_nzcvq, r2\n"
        "ldr lr, [r1, #52]\n"
        "ldm.w r1, {r0-r12}\n"
        "ldr pc, =slot + 1\n"
        ".global after\n.thumb_func\nafter:\n"
        "push.w {r0-r12, lr}\n"
        "mrs r4, apsr\n"
        "ldr r5, =out\n"
        "str r4, [r5, #56]\n"
        "pop.w {r0-r3, r6-r8}\n stmia r5!, {r0-r3, r6-r8}\n"
        "pop.w {r0-r3, r6-r8}\n stmia r5!, {r0-r3, r6-r8}\n"
        "pop {r4-r11, pc}\n"
        ".ltorg\n");
}

static const struct test_case *current;
void hardfault_handler(void) {
    put("fault in case "); put_hex(current - cases); put(" cfsr "); put_hex(REG(0xE000ED28));
    for (int i = 0; i < 4; i++) put(" "), put_hex(current->code[i]);
    put("\n"); quit(98);
}

static uint32_t rng;
static uint32_t next(void) { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return rng; }

int main(void) {
    static char line[9 * 256 + 1];
    int fill = 0;
    for (const struct test_case *t = cases; t < cases_end; t++) {
        current = t;
        rng = t->seed | 1;
        for (int i = 0; i < 14; i++) {
            uint32_t v = next(), k = next() & 15;
            // Mix in the values where carry, overflow and shifts go wrong.
            ctx.r[i] = k == 0 ? 0 : k == 1 ? 0xFFFFFFFF : k == 2 ? 0x80000000 : k == 3 ? 0x7FFFFFFF
                     : k <= 6 ? v & 63 : v;
        }
        ctx.apsr = next() & 0xF8000000;
        for (int i = 0; i < 64; i++) scratch[i] = next();
        if (t->base != 255) ctx.r[t->base == 14 ? 13 : t->base] = (uint32_t)&scratch[24 + (next() & 7)];
        if (t->index != 255) ctx.r[t->index == 14 ? 13 : t->index] = next() & 7;

        for (int i = 0; i < 12; i++) slot[i] = i < t->halfwords ? t->code[i] : 0xBF00;
        slot[12] = 0xF8DF; slot[13] = 0xF000;  // ldr.w pc, [pc, #0]
        slot[14] = (uint16_t)((uint32_t)after | 1);
        slot[15] = (uint32_t)after >> 16;
        __asm__ volatile("dsb\nisb");
        run_case();

        uint32_t h = 2166136261u;
        for (int i = 0; i < 14; i++) h = (h ^ out.r[i]) * 16777619u, h ^= h >> 15;
        h = (h ^ (out.apsr & 0xF8000000)) * 16777619u;
        for (int i = 0; i < 64; i++) h = (h ^ scratch[i]) * 16777619u, h ^= h >> 13;
        for (int i = 0; i < 8; i++) line[fill++] = "0123456789abcdef"[h >> (28 - 4 * i) & 15];
        line[fill++] = '\n';
        if (fill == 9 * 256 || t + 1 == cases_end) line[fill] = 0, put(line), fill = 0;
    }
    return 0;
}
