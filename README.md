# Cortex-M3 virtual chip

An ARM Cortex-M3 simulator in C++17. It runs unmodified firmware from the command line, under GDB, or in a web page through WebAssembly.

**[Live demo](https://soumyanilain.github.io/cortex-m3-sim/)**: step through a context switch, watch interrupts nest, or load your own `.elf`.

## What it models

- **Core:** the ARMv7-M integer instruction set, 16 and 32 bit, including IT blocks, bit fields, hardware divide, exclusive access and table branches
- **Exceptions:** priorities and preemption, tail-chaining, BASEPRI / PRIMASK / FAULTMASK, fault escalation to HardFault, lockup
- **Memory protection:** the eight-region PMSAv7 MPU with sub-regions, privilege levels and execute-never
- **Board:** the ARM MPS2 AN385 (UART, two timers, SysTick, LEDs, 8 MB of RAM), so the same binaries run on `qemu-system-arm -M mps2-an385`
- **Tools:** a Thumb-2 disassembler, an ELF loader with symbols, breakpoints, semihosting and a GDB remote server

## How it is tested

| Check | Compared with | Result |
|---|---|---|
| Random instructions: registers, flags and memory after each case | QEMU 8.2 | 1,000,000 cases over 5 seeds, all identical |
| Exception model: nesting, masking, 7 kinds of fault, MPU violations | QEMU 8.2 | identical logs |
| Disassembler over random code | GNU objdump | 199,946 of 199,946 agree |
| GDB session: break in a nested interrupt, step, unwind | gdb-multiarch | passes |

Bugs planted on purpose (a wrong overflow flag, a missing shift carry, `INT_MIN / -1`, a lost saturation flag) are all caught by the random test.

## Build and run

```sh
sudo apt install g++ make python3 gcc-arm-none-eabi qemu-system-arm gdb-multiarch
make                                   # build/m3sim
make test                              # everything in the table (one seed; try SEED=2)
build/m3sim firmware.elf --stats       # run firmware
build/m3sim firmware.elf --gdb 3333    # then in GDB: target remote :3333
make web                               # rebuild web/ (needs Emscripten)
```

## Reading the code

| File | What is in it |
|---|---|
| `src/cpu.cpp` | fetch, decode, execute; one function per encoding group in the ARM manual |
| `src/cpu_exceptions.cpp` | exception entry and return, priorities, MPU, SysTick, system registers |
| `src/devices.hpp` | UART, timer, LEDs |
| `src/disasm.cpp` | disassembler |
| `src/gdbstub.cpp` | GDB remote serial protocol |
| `src/wasm_api.cpp`, `web/` | browser build and debugger page |
| `tests/difftest*` | the random instruction generator and its on-target harness |

## Design choices

- **Interpreter, not a JIT.** It is easy to check against the manual, and at 60 to 80 million instructions a second it already outruns the 25 MHz board.
- **Devices are lazy.** They catch up only when their next event is due or the CPU touches a register, and WFI skips straight to that event.
- **Faults never leave half-finished state.** Loads are read in full before any register is written, so a faulting `LDM` can be restarted.

## Limits

Cycle counts are a simple approximation, not cycle-accurate. There is no FPU, no DSP extension and no bit-banding, and three priority bits are implemented, as on the AN385. UNPREDICTABLE encodings are not checked.
