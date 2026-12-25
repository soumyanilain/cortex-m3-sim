// Command-line front end:  m3sim firmware.elf [--gdb PORT] [--cycles N] [--stats] [--input TEXT] [--disasm]
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iterator>

#include "gdbstub.hpp"
#include "machine.hpp"

int main(int argc, char** argv) {
    const char* path = nullptr;
    std::string input;
    uint64_t max_cycles = UINT64_MAX;
    int gdb_port = 0;
    bool stats = false, disasm = false;
    for (int i = 1; i < argc; i++) {
        const std::string a = argv[i];
        const bool has_value = i + 1 < argc;
        if (a == "--gdb" && has_value) gdb_port = atoi(argv[++i]);
        else if (a == "--cycles" && has_value) max_cycles = strtoull(argv[++i], nullptr, 0);
        else if (a == "--input" && has_value) input = argv[++i];
        else if (a == "--stats") stats = true;
        else if (a == "--disasm") disasm = true;
        else if (a[0] != '-') path = argv[i];
        else return fprintf(stderr, "unknown option %s\n", argv[i]), 2;
    }
    if (!path) return fprintf(stderr, "usage: m3sim firmware.elf [--gdb PORT] [--cycles N] [--input TEXT] [--stats] [--disasm]\n"), 2;

    std::ifstream f(path, std::ios::binary);
    if (!f) return fprintf(stderr, "cannot open %s\n", path), 2;
    const std::vector<uint8_t> elf((std::istreambuf_iterator<char>(f)), {});

    m3::Machine m;
    m.uart->on_tx = [](char c) { putchar(c); };
    m.cpu.on_semihost_char = [](char c) { putchar(c); };
    const std::string err = m.load_elf(elf.data(), elf.size());
    if (!err.empty()) return fprintf(stderr, "%s: %s\n", path, err.c_str()), 2;

    if (disasm) {  // "addr: text" for every halfword-aligned instruction read from stdin
        unsigned addr;
        while (scanf("%x", &addr) == 1) {
            uint32_t a = 0, b = 0;
            int size;
            m.cpu.debug_read(addr, 2, a);
            m.cpu.debug_read(addr + 2, 2, b);
            printf("%x: %s\n", addr, m3::disassemble(addr, uint16_t(a), uint16_t(b), size).c_str());
        }
        return 0;
    }

    for (char c : input) m.uart->receive(c);
    if (gdb_port) return m3::serve_gdb(m, gdb_port);

    const auto t0 = std::chrono::steady_clock::now();
    while (m.cpu.stop_reason() == m3::Stop::None && m.cpu.cycles() < max_cycles)
        m.run(uint32_t(std::min<uint64_t>(max_cycles - m.cpu.cycles(), 50'000'000)));
    const double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    fflush(stdout);
    if (stats)
        fprintf(stderr, "%llu instructions, %llu cycles, %llu exceptions (%llu tail-chained), %.1f MIPS\n",
                (unsigned long long)m.cpu.instructions(), (unsigned long long)m.cpu.cycles(),
                (unsigned long long)m.cpu.exceptions_taken(), (unsigned long long)m.cpu.tail_chains(),
                m.cpu.instructions() / s / 1e6);
    switch (m.cpu.stop_reason()) {
        case m3::Stop::Lockup:
            return fprintf(stderr, "LOCKUP at pc=%08x cfsr=%08x\n", m.cpu.reg(15), m.cpu.fault_status()), 3;
        case m3::Stop::Breakpoint: return fprintf(stderr, "BKPT at pc=%08x\n", m.cpu.reg(15)), 3;
        default: return m.cpu.exit_code();
    }
}
