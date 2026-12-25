// GDB remote serial protocol server, so a stock arm-none-eabi-gdb can attach.
#pragma once
#include "machine.hpp"

namespace m3 {
// Listens on 127.0.0.1:port, serves one GDB session, returns when it detaches.
int serve_gdb(Machine& machine, int port);
}
