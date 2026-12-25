// The whole board: CPU, memories, peripherals, ELF loading and breakpoints.
#pragma once
#include <set>
#include <string>
#include <vector>

#include "cpu.hpp"
#include "devices.hpp"

namespace m3 {

struct Symbol {
    std::string name;
    uint32_t addr, size;
    bool is_func;
};

class Machine {
public:
    static constexpr uint32_t kClockHz = 25'000'000;

    Machine();

    // Loads the PT_LOAD segments and the symbol table. Returns "" or an error message.
    std::string load_elf(const uint8_t* data, size_t size);
    void reset();

    // Runs up to `cycles`; stops early at a breakpoint, lockup or semihosting exit.
    uint32_t run(uint32_t cycles);

    const Symbol* find(const std::string& name) const;
    const Symbol* function_at(uint32_t addr) const;

    Bus bus;
    Cpu cpu;
    Uart* uart = nullptr;
    FpgaIo* fpgaio = nullptr;
    std::set<uint32_t> breakpoints;
    std::vector<Symbol> symbols;
    bool hit_breakpoint = false;

private:
    void build_board();
    std::vector<std::pair<uint32_t, std::vector<uint8_t>>> image_;
};

// Decodes one instruction. `size` becomes 2 or 4.
std::string disassemble(uint32_t addr, uint16_t hw1, uint16_t hw2, int& size);

}  // namespace m3
