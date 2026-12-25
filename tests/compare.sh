#!/bin/sh
# Runs each ELF on QEMU and on m3sim and insists on identical output.
set -e
for elf in "$@"; do
    base=${elf%.elf}
    timeout 60 qemu-system-arm -M mps2-an385 -display none -serial null -monitor none \
        -semihosting-config enable=on,target=native,userspace=on -kernel "$elf" > "$base.qemu.txt" 2>&1
    timeout 60 build/m3sim "$elf" > "$base.sim.txt"
    if cmp -s "$base.qemu.txt" "$base.sim.txt"; then
        echo "PASS  $(basename "$base"): $(wc -l < "$base.sim.txt") lines of output identical to QEMU"
    else
        echo "FAIL  $(basename "$base")"; diff "$base.qemu.txt" "$base.sim.txt" | head -20; exit 1
    fi
done
