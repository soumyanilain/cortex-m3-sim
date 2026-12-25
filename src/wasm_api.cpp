// Flat C interface used by the web pages (see web/sim-api.js).
#include <emscripten.h>

#include "machine.hpp"

namespace {
m3::Machine machine;
std::string tx, text;  // UART output waiting for JavaScript; last returned string
const char* keep(std::string s) { text = std::move(s); return text.c_str(); }
}  // namespace

extern "C" {
EMSCRIPTEN_KEEPALIVE const char* sim_load(const uint8_t* elf, uint32_t size) {
    machine.uart->on_tx = [](char c) { tx += c; };
    machine.cpu.on_semihost_char = [](char c) { tx += c; };
    tx.clear();
    return keep(machine.load_elf(elf, size));
}
EMSCRIPTEN_KEEPALIVE void sim_reset() { tx.clear(); machine.reset(); }
EMSCRIPTEN_KEEPALIVE uint32_t sim_run(uint32_t cycles) { return machine.run(cycles); }
EMSCRIPTEN_KEEPALIVE uint32_t sim_step() { machine.cpu.clear_stop(); return machine.cpu.step(); }
// 0 running, 1 BKPT, 2 lockup, 3 exit, 4 debugger breakpoint
EMSCRIPTEN_KEEPALIVE int sim_status() {
    return machine.hit_breakpoint ? 4 : static_cast<int>(machine.cpu.stop_reason());
}
EMSCRIPTEN_KEEPALIVE int sim_exit_code() { return machine.cpu.exit_code(); }

// 0-15 = r0-r15, then xPSR, MSP, PSP, PRIMASK, BASEPRI, CONTROL, CFSR
EMSCRIPTEN_KEEPALIVE uint32_t sim_reg(int i) {
    const m3::Cpu& c = machine.cpu;
    switch (i) {
        case 16: return c.xpsr();
        case 17: return c.msp();
        case 18: return c.psp();
        case 19: return c.primask();
        case 20: return c.basepri();
        case 21: return c.control();
        case 22: return c.fault_status();
        default: return c.reg(i & 15);
    }
}
EMSCRIPTEN_KEEPALIVE int sim_sleeping() { return machine.cpu.sleeping(); }
EMSCRIPTEN_KEEPALIVE double sim_cycles() { return double(machine.cpu.cycles()); }
EMSCRIPTEN_KEEPALIVE double sim_instructions() { return double(machine.cpu.instructions()); }
EMSCRIPTEN_KEEPALIVE double sim_exceptions() { return double(machine.cpu.exceptions_taken()); }
EMSCRIPTEN_KEEPALIVE double sim_tail_chains() { return double(machine.cpu.tail_chains()); }
EMSCRIPTEN_KEEPALIVE uint32_t sim_leds() { return machine.fpgaio->leds(); }
EMSCRIPTEN_KEEPALIVE int sim_exc_state(int e) {  // bit 0 active, bit 1 pending
    return machine.cpu.active(e) | machine.cpu.pending(e) << 1;
}

// One word as a debugger sees it; also works for the system registers at 0xE0000000.
EMSCRIPTEN_KEEPALIVE uint32_t sim_peek(uint32_t addr) {
    uint32_t v = 0;
    machine.cpu.debug_read(addr, 4, v);
    return v;
}
EMSCRIPTEN_KEEPALIVE uint8_t* sim_memory(uint32_t addr, uint32_t size) { return machine.bus.ram(addr, size); }
EMSCRIPTEN_KEEPALIVE void sim_uart_send(int c) { machine.uart->receive(char(c)); machine.bus.sync(); }
EMSCRIPTEN_KEEPALIVE const char* sim_uart_take() { std::string s; s.swap(tx); return keep(std::move(s)); }

EMSCRIPTEN_KEEPALIVE uint32_t sim_symbol(const char* name) {
    const m3::Symbol* s = machine.find(name);
    return s ? s->addr : 0xFFFFFFFFu;
}
EMSCRIPTEN_KEEPALIVE const char* sim_function_at(uint32_t addr) {
    const m3::Symbol* s = machine.function_at(addr);
    if (!s) return "";
    return keep(addr == s->addr ? s->name : s->name + "+" + std::to_string(addr - s->addr));
}
EMSCRIPTEN_KEEPALIVE const char* sim_functions() {  // "addr name\n" for every function
    std::string out;
    for (auto& s : machine.symbols)
        if (s.is_func) out += std::to_string(s.addr) + " " + s.name + "\n";
    return keep(out);
}
EMSCRIPTEN_KEEPALIVE const char* sim_disasm(uint32_t addr) {  // "size text"
    uint32_t a = 0, b = 0;
    if (!machine.cpu.debug_read(addr, 2, a)) return "";
    machine.cpu.debug_read(addr + 2, 2, b);
    int size;
    const std::string t = m3::disassemble(addr, uint16_t(a), uint16_t(b), size);
    return keep(std::to_string(size) + " " + t);
}
EMSCRIPTEN_KEEPALIVE void sim_breakpoint(uint32_t addr, int on) {
    if (on) machine.breakpoints.insert(addr); else machine.breakpoints.erase(addr);
}
}
