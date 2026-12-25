#!/bin/sh
# Attaches a real GDB, breaks inside a nested interrupt and checks the backtrace.
GDB=${GDB:-gdb-multiarch}
build/m3sim build/exceptions.elf --gdb 3399 > /dev/null 2>&1 &
sleep 1
out=$(timeout 30 "$GDB" -q -batch -ex "target remote :3399" -ex "break irq3_handler" -ex continue -ex bt \
      -ex "stepi" -ex delete -ex continue build/exceptions.elf 2>&1)
for want in "irq3_handler ()" "signal handler called" "irq2_handler ()" "main ()" "exited normally"; do
    echo "$out" | grep -qF "$want" || { echo "FAIL  gdb: missing '$want'"; echo "$out"; exit 1; }
done
echo "PASS  gdb: break, step and unwind through nested interrupts"
