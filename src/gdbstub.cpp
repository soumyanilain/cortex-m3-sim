#include "gdbstub.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cstdio>
#include <cstdlib>

namespace m3 {
namespace {

// Tells GDB this is an M-profile core, so it knows about xPSR and EXC_RETURN frames.
const char kTargetXml[] =
    "<?xml version=\"1.0\"?><!DOCTYPE target SYSTEM \"gdb-target.dtd\"><target>"
    "<architecture>arm</architecture><feature name=\"org.gnu.gdb.arm.m-profile\">"
    "<reg name=\"r0\" bitsize=\"32\"/><reg name=\"r1\" bitsize=\"32\"/><reg name=\"r2\" bitsize=\"32\"/>"
    "<reg name=\"r3\" bitsize=\"32\"/><reg name=\"r4\" bitsize=\"32\"/><reg name=\"r5\" bitsize=\"32\"/>"
    "<reg name=\"r6\" bitsize=\"32\"/><reg name=\"r7\" bitsize=\"32\"/><reg name=\"r8\" bitsize=\"32\"/>"
    "<reg name=\"r9\" bitsize=\"32\"/><reg name=\"r10\" bitsize=\"32\"/><reg name=\"r11\" bitsize=\"32\"/>"
    "<reg name=\"r12\" bitsize=\"32\"/><reg name=\"sp\" bitsize=\"32\" type=\"data_ptr\"/>"
    "<reg name=\"lr\" bitsize=\"32\"/><reg name=\"pc\" bitsize=\"32\" type=\"code_ptr\"/>"
    "<reg name=\"xpsr\" bitsize=\"32\" regnum=\"25\"/></feature></target>";

class Session {
public:
    Session(Machine& m, int fd) : m_(m), fd_(fd) {}

    void serve() {
        std::string pkt;
        while (receive(pkt)) {
            if (pkt[0] == 'k') return;
            if (pkt[0] == 'D') { send("OK"); return; }
            send(handle(pkt));
        }
    }

private:
    static std::string hex32(uint32_t v) {  // registers travel in target byte order
        char b[9];
        snprintf(b, sizeof b, "%02x%02x%02x%02x", v & 255, v >> 8 & 255, v >> 16 & 255, v >> 24);
        return b;
    }
    static uint32_t parse32(const std::string& s, size_t at) {
        uint32_t v = 0;
        for (int i = 0; i < 4; i++)
            v |= uint32_t(strtoul(s.substr(at + 2 * i, 2).c_str(), nullptr, 16)) << (8 * i);
        return v;
    }
    uint32_t read_reg(unsigned n) const { return n < 16 ? m_.cpu.reg(int(n)) : m_.cpu.xpsr(); }
    void write_reg(unsigned n, uint32_t v) {
        if (n < 16) m_.cpu.set_reg(int(n), v); else m_.cpu.set_xpsr(v);
    }

    std::string stop_reply() const {
        switch (m_.cpu.stop_reason()) {
            case Stop::Exit: { char b[8]; snprintf(b, sizeof b, "W%02x", m_.cpu.exit_code() & 255); return b; }
            case Stop::Lockup: return "S0b";  // SIGSEGV
            default: return "S05";            // SIGTRAP
        }
    }

    bool interrupted() const {  // Ctrl-C arrives as a bare 0x03 byte
        pollfd p{fd_, POLLIN, 0};
        if (poll(&p, 1, 0) <= 0) return false;
        char c;
        return recv(fd_, &c, 1, 0) <= 0 || c == 3;
    }

    std::string handle(const std::string& p) {
        unsigned a = 0, b = 0, t = 0;
        switch (p[0]) {
            case '?': return "S05";
            case 'g': {
                std::string s;
                for (unsigned i = 0; i < 17; i++) s += hex32(read_reg(i));
                return s;
            }
            case 'G':
                if (p.size() < 1 + 17 * 8) return "E01";
                for (unsigned i = 0; i < 17; i++) write_reg(i, parse32(p, 1 + 8 * i));
                return "OK";
            case 'p': return hex32(read_reg(unsigned(strtoul(p.c_str() + 1, nullptr, 16))));
            case 'P': {
                const size_t eq = p.find('=');
                if (eq == std::string::npos) return "E01";
                write_reg(unsigned(strtoul(p.c_str() + 1, nullptr, 16)), parse32(p, eq + 1));
                return "OK";
            }
            case 'm': {
                if (sscanf(p.c_str(), "m%x,%x", &a, &b) != 2 || b > 0x1000) return "E01";
                std::string s;
                for (unsigned i = 0; i < b; i++) {
                    uint32_t v;
                    if (!m_.cpu.debug_read(a + i, 1, v)) return s.empty() ? "E14" : s;
                    char h[3];
                    snprintf(h, sizeof h, "%02x", v & 255);
                    s += h;
                }
                return s;
            }
            case 'M': {
                const size_t colon = p.find(':');
                if (sscanf(p.c_str(), "M%x,%x", &a, &b) != 2 || colon == std::string::npos) return "E01";
                for (unsigned i = 0; i < b && colon + 2 + 2 * i < p.size(); i++)
                    if (!m_.cpu.debug_write(a + i, 1, uint32_t(strtoul(p.substr(colon + 1 + 2 * i, 2).c_str(), nullptr, 16))))
                        return "E14";
                return "OK";
            }
            case 'Z': case 'z':
                if (sscanf(p.c_str() + 1, "%x,%x", &t, &a) != 2 || t > 1) return "";
                if (p[0] == 'Z') m_.breakpoints.insert(a); else m_.breakpoints.erase(a);
                return "OK";
            case 's': m_.cpu.clear_stop(); m_.cpu.step(); return stop_reply();
            case 'c':
                m_.cpu.clear_stop();
                do m_.run(1'000'000);
                while (!m_.hit_breakpoint && m_.cpu.stop_reason() == Stop::None && !interrupted());
                return stop_reply();
            case 'H': return "OK";
            case 'q':
                if (p.rfind("qSupported", 0) == 0) return "PacketSize=2000;qXfer:features:read+";
                if (p.rfind("qXfer:features:read:target.xml:", 0) == 0) {
                    if (sscanf(p.c_str() + 31, "%x,%x", &a, &b) != 2) return "E01";
                    const std::string xml = kTargetXml;
                    if (a >= xml.size()) return "l";
                    return (a + b >= xml.size() ? "l" : "m") + xml.substr(a, b);
                }
                if (p == "qAttached") return "1";
                return "";
            default: return "";  // empty reply = "not supported"
        }
    }

    // Packets look like $payload#checksum, acknowledged with '+'.
    bool receive(std::string& out) {
        char c;
        for (;;) {
            do if (recv(fd_, &c, 1, 0) <= 0) return false; while (c != '$');
            out.clear();
            uint8_t sum = 0;
            while (recv(fd_, &c, 1, 0) > 0 && c != '#') out += c, sum = uint8_t(sum + c);
            char cs[3] = {};
            if (recv(fd_, cs, 2, MSG_WAITALL) != 2) return false;
            const bool ok = strtoul(cs, nullptr, 16) == sum && !out.empty();
            if (write(fd_, ok ? "+" : "-", 1) != 1) return false;
            if (ok) return true;
        }
    }
    void send(const std::string& s) {
        uint8_t sum = 0;
        for (char c : s) sum = uint8_t(sum + c);
        char tail[4];
        snprintf(tail, sizeof tail, "#%02x", sum);
        const std::string pkt = "$" + s + tail;
        if (write(fd_, pkt.data(), pkt.size()) < 0) perror("gdb write");
    }

    Machine& m_;
    int fd_;
};

}  // namespace

int serve_gdb(Machine& m, int port) {
    const int ls = socket(AF_INET, SOCK_STREAM, 0);
    const int one = 1;
    setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(uint16_t(port));
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);  // local machine only
    if (bind(ls, reinterpret_cast<sockaddr*>(&addr), sizeof addr) || listen(ls, 1)) return perror("gdb"), 1;
    fprintf(stderr, "waiting for GDB: target remote :%d\n", port);
    const int fd = accept(ls, nullptr, nullptr);
    close(ls);
    if (fd < 0) return perror("accept"), 1;
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
    Session(m, fd).serve();
    close(fd);
    return 0;
}

}  // namespace m3
