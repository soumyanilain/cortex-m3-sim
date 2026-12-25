#include "bus.hpp"

namespace m3 {

bool Bus::read(uint32_t addr, uint32_t size, uint32_t& out) {
    if (uint8_t* p = ram(addr, size)) {
        out = 0;
        std::memcpy(&out, p, size);  // host and target are both little-endian
        return true;
    }
    for (auto& d : devices_) {
        const uint32_t off = addr - d.base;
        if (off < d.size) {
            // Sub-word reads pick the right byte lanes out of the 32-bit register.
            sync();
            const uint32_t word = d.dev->read(off & ~3u);
            const uint32_t shifted = word >> ((off & 3) * 8);
            update_deadline();
            out = size == 4 ? shifted : shifted & ((1u << (size * 8)) - 1);
            return true;
        }
    }
    return false;
}

bool Bus::write(uint32_t addr, uint32_t size, uint32_t value) {
    if (uint8_t* p = ram(addr, size)) {
        std::memcpy(p, &value, size);
        return true;
    }
    for (auto& d : devices_) {
        const uint32_t off = addr - d.base;
        if (off < d.size) {
            sync();
            d.dev->write(off & ~3u, value << ((off & 3) * 8));
            update_deadline();
            return true;
        }
    }
    return false;
}

}  // namespace m3
