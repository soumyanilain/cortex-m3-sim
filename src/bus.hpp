// Memory map and memory-mapped devices.
#pragma once
#include <algorithm>
#include <cstdint>
#include <cstring>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace m3 {

// A memory-mapped peripheral. Registers are 32 bits wide.
class Device {
public:
    virtual ~Device() = default;
    virtual uint32_t read(uint32_t offset) = 0;
    virtual void write(uint32_t offset, uint32_t value) = 0;
    // Advance device time. Called with the cycles the CPU just consumed.
    virtual void tick(uint32_t /*cycles*/) {}
    // Cycles until this device next needs attention (lets WFI skip idle time).
    virtual uint64_t next_event() const { return UINT64_MAX; }
};

// Level of an interrupt line, driven by a device into the NVIC.
using IrqLine = std::function<void(bool level)>;

class Bus {
public:
    struct Ram {
        uint32_t base;
        std::vector<uint8_t> bytes;
    };

    void add_ram(uint32_t base, uint32_t size) {
        rams_.push_back({base, std::vector<uint8_t>(size)});
    }
    void add_device(uint32_t base, uint32_t size, std::unique_ptr<Device> dev) {
        devices_.push_back({base, size, std::move(dev)});
    }

    // Raw pointer to RAM, or nullptr when [addr, addr+size) is not plain memory.
    uint8_t* ram(uint32_t addr, uint32_t size) {
        for (auto& r : rams_) {
            const uint32_t off = addr - r.base;
            if (off < r.bytes.size() && size <= r.bytes.size() - off) return r.bytes.data() + off;
        }
        return nullptr;
    }

    // Both return false when nothing is mapped there: the CPU turns that into a BusFault.
    bool read(uint32_t addr, uint32_t size, uint32_t& out);
    bool write(uint32_t addr, uint32_t size, uint32_t value);

    // Devices are not ticked on every instruction. Cycles accumulate until one of
    // them has something to do, or until the CPU touches a device register.
    void tick(uint32_t cycles) {
        lag_ += cycles;
        if (lag_ >= deadline_) sync();
    }
    void sync() {
        const uint32_t lag = static_cast<uint32_t>(lag_);
        lag_ = 0;
        for (auto& d : devices_) d.dev->tick(lag);
        update_deadline();
    }
    void update_deadline() {
        deadline_ = UINT64_MAX;
        for (auto& d : devices_) deadline_ = std::min(deadline_, d.dev->next_event());
        deadline_ = std::min<uint64_t>(deadline_, 1u << 30);
    }
    uint64_t next_event() const { return deadline_ > lag_ ? deadline_ - lag_ : 1; }
    void clear_ram() {
        for (auto& r : rams_) std::fill(r.bytes.begin(), r.bytes.end(), 0);
    }

private:
    struct Mapped {
        uint32_t base, size;
        std::unique_ptr<Device> dev;
    };
    std::vector<Ram> rams_;
    std::vector<Mapped> devices_;
    uint64_t lag_ = 0, deadline_ = 0;
};

}  // namespace m3
