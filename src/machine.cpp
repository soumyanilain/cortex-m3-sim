#include "machine.hpp"

#include <algorithm>

namespace m3 {

Machine::Machine() : cpu(bus) { build_board(); }

// Memory map of the MPS2 AN385 FPGA image, the same board QEMU calls "mps2-an385".
void Machine::build_board() {
    bus.add_ram(0x00000000, 4 << 20);
    bus.add_ram(0x20000000, 4 << 20);
    auto line = [this](int irq) { return [this, irq](bool level) { cpu.set_irq(irq, level); }; };
    bus.add_device(0x40000000, 0x1000, std::make_unique<Timer>(line(8)));
    bus.add_device(0x40001000, 0x1000, std::make_unique<Timer>(line(9)));
    auto u = std::make_unique<Uart>(line(0), line(1));
    uart = u.get();
    bus.add_device(0x40004000, 0x1000, std::move(u));
    auto f = std::make_unique<FpgaIo>();
    fpgaio = f.get();
    bus.add_device(0x40028000, 0x1000, std::move(f));
}

void Machine::reset() {
    bus.clear_ram();
    for (auto& [addr, bytes] : image_)
        if (uint8_t* p = bus.ram(addr, uint32_t(bytes.size()))) std::copy(bytes.begin(), bytes.end(), p);
    cpu.reset();
    hit_breakpoint = false;
}

std::string Machine::load_elf(const uint8_t* d, size_t n) {
    // Every field is bounds-checked: the file comes from whoever uses the web page.
    auto u16 = [&](size_t o) -> uint32_t { return o + 2 <= n ? d[o] | d[o + 1] << 8 : 0; };
    auto u32 = [&](size_t o) -> uint32_t { return u16(o) | u16(o + 2) << 16; };
    if (n < 52 || std::memcmp(d, "\x7f" "ELF", 4) != 0) return "not an ELF file";
    if (d[4] != 1 || d[5] != 1 || u16(18) != 40) return "not a 32-bit little-endian ARM ELF";

    decltype(image_) image;
    const size_t phoff = u32(28), phnum = u16(44);
    for (size_t i = 0; i < phnum; i++) {
        const size_t ph = phoff + i * 32;
        const uint32_t off = u32(ph + 4), paddr = u32(ph + 12), filesz = u32(ph + 16);
        if (u32(ph) != 1 || filesz == 0) continue;
        if (uint64_t(off) + filesz > n) return "truncated ELF segment";
        if (!bus.ram(paddr, filesz)) return "a segment loads outside the board's memory";
        image.emplace_back(paddr, std::vector<uint8_t>(d + off, d + off + filesz));
    }
    if (image.empty()) return "no loadable segments";

    symbols.clear();
    const size_t shoff = u32(32), shnum = u16(48);
    for (size_t i = 0; i < shnum; i++) {
        const size_t sh = shoff + i * 40;
        if (u32(sh + 4) != 2) continue;  // SHT_SYMTAB
        const size_t tab = u32(sh + 16), bytes = u32(sh + 20), str = u32(shoff + u32(sh + 24) * 40 + 16);
        for (size_t s = tab; s + 16 <= tab + bytes && s + 16 <= n; s += 16) {
            const uint32_t type = d[s + 12] & 15;
            if (type != 1 && type != 2) continue;  // objects and functions only
            std::string name;
            for (size_t p = str + u32(s); p < n && d[p] && name.size() < 200; p++) name += char(d[p]);
            symbols.push_back({name, type == 2 ? u32(s + 4) & ~1u : u32(s + 4), u32(s + 8), type == 2});
        }
    }
    std::sort(symbols.begin(), symbols.end(), [](auto& a, auto& b) { return a.addr < b.addr; });
    image_ = std::move(image);
    breakpoints.clear();
    reset();
    return "";
}

uint32_t Machine::run(uint32_t cycles) {
    hit_breakpoint = false;
    if (breakpoints.empty()) return cpu.run(cycles);
    uint32_t used = 0;
    while (used < cycles && cpu.stop_reason() == Stop::None) {
        used += cpu.sleeping() ? cpu.run(1) : cpu.step();
        if (!cpu.sleeping() && breakpoints.count(cpu.reg(15))) {
            hit_breakpoint = true;
            break;
        }
    }
    return used;
}

const Symbol* Machine::find(const std::string& name) const {
    for (auto& s : symbols)
        if (s.name == name) return &s;
    return nullptr;
}

const Symbol* Machine::function_at(uint32_t addr) const {
    const Symbol* best = nullptr;
    for (auto& s : symbols) {
        if (s.addr > addr) break;
        if (s.is_func && addr < s.addr + std::max(2u, s.size)) best = &s;
    }
    return best;
}

}  // namespace m3
