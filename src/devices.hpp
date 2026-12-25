// Peripherals of the ARM MPS2 AN385 board that this simulator models.
// Register layouts come from the Cortex-M System Design Kit (CMSDK) manual.
#pragma once
#include <deque>

#include "bus.hpp"

namespace m3 {

// CMSDK APB UART: one-byte buffers each way, separate RX and TX interrupts.
class Uart : public Device {
public:
    Uart(IrqLine rx, IrqLine tx) : rx_irq_(std::move(rx)), tx_irq_(std::move(tx)) {}

    std::function<void(char)> on_tx;
    void receive(char c) { host_queue_.push_back(uint8_t(c)); }

    uint32_t read(uint32_t off) override {
        switch (off) {
            case 0x00: rx_full_ = false; return rx_;
            case 0x04: return uint32_t(tx_left_ > 0) | uint32_t(rx_full_) << 1;
            case 0x08: return ctrl_;
            case 0x0C: return int_;
            case 0x10: return baud_;
            default: return 0;
        }
    }
    void write(uint32_t off, uint32_t v) override {
        switch (off) {
            case 0x00:
                if ((ctrl_ & 1) && tx_left_ == 0) tx_ = uint8_t(v), tx_left_ = byte_time();
                break;
            case 0x08: ctrl_ = v & 0x7F; break;
            case 0x0C: int_ &= ~v; update(); break;
            case 0x10: baud_ = v & 0xFFFFF; break;
            default: break;
        }
    }
    void tick(uint32_t c) override {
        if (tx_left_) {
            tx_left_ -= std::min(tx_left_, c);
            if (!tx_left_) {
                if (on_tx) on_tx(char(tx_));
                if (ctrl_ & 4) int_ |= 1;
            }
        }
        rx_gap_ -= std::min(rx_gap_, c);
        if (!rx_gap_ && !rx_full_ && (ctrl_ & 2) && !host_queue_.empty()) {
            rx_ = host_queue_.front();
            host_queue_.pop_front();
            rx_full_ = true;
            rx_gap_ = byte_time();
            if (ctrl_ & 8) int_ |= 2;
        }
        update();
    }
    uint64_t next_event() const override {
        uint64_t n = UINT64_MAX;
        if (tx_left_) n = tx_left_;
        if (!host_queue_.empty() && !rx_full_) n = std::min<uint64_t>(n, std::max(1u, rx_gap_));
        return n;
    }

private:
    uint32_t byte_time() const { return std::max(16u, baud_) * 10; }  // start + 8 data + stop
    void update() { tx_irq_(int_ & 1); rx_irq_(int_ & 2); }

    IrqLine rx_irq_, tx_irq_;
    std::deque<uint8_t> host_queue_;
    uint32_t ctrl_ = 0, int_ = 0, baud_ = 0, tx_left_ = 0, rx_gap_ = 0;
    uint8_t tx_ = 0, rx_ = 0;
    bool rx_full_ = false;
};

// CMSDK APB timer: 32-bit down-counter with reload and interrupt.
class Timer : public Device {
public:
    explicit Timer(IrqLine irq) : irq_(std::move(irq)) {}

    uint32_t read(uint32_t off) override {
        switch (off) {
            case 0x0: return ctrl_;
            case 0x4: return value_;
            case 0x8: return reload_;
            case 0xC: return int_;
            default: return 0;
        }
    }
    void write(uint32_t off, uint32_t v) override {
        switch (off) {
            case 0x0: ctrl_ = v & 15; break;
            case 0x4: value_ = v; break;
            case 0x8: reload_ = value_ = v; break;
            case 0xC: int_ &= ~v; irq_(int_); break;
            default: break;
        }
    }
    void tick(uint32_t c) override {
        if (!(ctrl_ & 1) || !(value_ | reload_)) return;
        while (c) {
            if (!value_) { value_ = reload_; c--; if (!reload_) return; continue; }
            const uint32_t d = std::min(c, value_);
            value_ -= d;
            c -= d;
            if (!value_ && (ctrl_ & 8)) int_ = 1, irq_(true);
        }
    }
    uint64_t next_event() const override {
        if (!(ctrl_ & 1) || !(value_ | reload_)) return UINT64_MAX;
        return value_ ? value_ : uint64_t(reload_) + 1;
    }

private:
    IrqLine irq_;
    uint32_t ctrl_ = 0, value_ = 0, reload_ = 0, int_ = 0;
};

// FPGA I/O block: only the two user LEDs do anything.
class FpgaIo : public Device {
public:
    uint32_t read(uint32_t off) override { return off == 0 ? leds_ : 0; }
    void write(uint32_t off, uint32_t v) override { if (off == 0) leds_ = v & 3; }
    uint32_t leds() const { return leds_; }

private:
    uint32_t leds_ = 0;
};

}  // namespace m3
