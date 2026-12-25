#!/usr/bin/env python3
"""Compare our disassembler with GNU objdump over random and real code."""
import os, re, struct, subprocess, sys

CROSS = os.environ.get("CROSS", "arm-none-eabi-")


def norm(s):
    s = re.split(r"\s*[;@]", s)[0].replace("\t", " ")
    s = re.sub(r"<[^>]*>", "", s).replace("0x", "")
    return re.sub(r"\s+", " ", s).strip().lower()


def objdump(elf):
    text = subprocess.run([CROSS + "objdump", "-d", elf], capture_output=True, text=True, check=True).stdout
    out = {}
    for line in text.splitlines():
        m = re.match(r"\s*([0-9a-f]+):\t([0-9a-f ]+?)\s*\t(.+)", line)
        if m:
            out[int(m[1], 16)] = m[3]
    return out


def random_elf(count):
    """Pack the difftest instructions back to back into a .text section."""
    raw = open("build/cases.bin", "rb").read()
    halfwords = []
    for i in range(min(count, len(raw) // 16)):
        f = struct.unpack_from("<I4H4B", raw, i * 16)
        code = f[1:1 + f[5]]
        if code[0] >> 8 == 0xBF:      # inside IT blocks objdump rewrites mnemonics
            continue
        halfwords += code
    open("build/rand.bin", "wb").write(struct.pack(f"<{len(halfwords)}H", *halfwords))
    open("build/rand.s", "w").write(
        ".syntax unified\n.thumb\n.text\n.global f\n.thumb_func\nf:\n nop\n .incbin \"build/rand.bin\"\n")
    subprocess.run([CROSS + "gcc", "-mcpu=cortex-m3", "-mthumb", "-nostdlib", "-Wl,-Ttext=0", "-Wl,-e,f",
                    "build/rand.s", "-o", "build/rand.elf"], check=True)
    text = subprocess.run([CROSS + "objdump", "-D", "-b", "binary", "-m", "arm", "-M", "force-thumb",
                           "build/rand.bin"], capture_output=True, text=True, check=True).stdout
    out = {}
    for line in text.splitlines():
        m = re.match(r"\s*([0-9a-f]+):\t([0-9a-f ]+?)\s*\t(.+)", line)
        if m:
            out[int(m[1], 16) + 2] = (m[3], int(m[1], 16))
    return out


def ours(elf, addrs):
    r = subprocess.run(["build/m3sim", elf, "--disasm"], input="\n".join(f"{a:x}" for a in addrs),
                       capture_output=True, text=True, check=True).stdout
    return dict((int(a, 16), t) for a, t in (l.split(": ", 1) for l in r.splitlines()))


def compare(name, theirs, mine):
    bad = [(a, theirs[a], mine[a]) for a in theirs if norm(theirs[a]) != norm(mine[a])]
    print(f"{name}: {len(theirs) - len(bad)}/{len(theirs)} instructions match objdump")
    for a, t, m in bad[:int(os.environ.get("SHOW", 10))]:
        print(f"  {a:6x}  objdump: {norm(t):40}  ours: {norm(m)}")
    return len(bad)


bad = 0
rand = random_elf(int(sys.argv[1]) if len(sys.argv) > 1 else 50000)
# The random blob sits 2 bytes later in the ELF, so branch targets shift; skip those.
rand = {a: t for a, (t, _) in rand.items() if not re.match(r"(b|cb|bl)(n?z|eq|ne|cs|cc|mi|pl|vs|vc|hi|ls|ge|lt|gt|le)?(\.[nw])?\s", t)}
bad += compare("random", rand, ours("build/rand.elf", rand))
for elf in sys.argv[2:]:
    code = {a: t for a, t in objdump(elf).items() if not t.startswith((".word", ".short", ".byte"))}
    # Drop instructions inside IT blocks: objdump adds the condition there.
    keep, left = {}, 0
    for a in sorted(code):
        if left:
            left -= 1
            continue
        keep[a] = code[a]
        m = re.match(r"i(t[te]*)\s", code[a])
        if m:
            left = len(m[1])
    bad += compare(os.path.basename(elf), keep, ours(elf, keep))
sys.exit(bad != 0)
