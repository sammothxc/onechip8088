#!/usr/bin/env python3
"""Make rtl/mcl86/ucode_oc.hex: MCL86 Version 4 microcode (ucode_v4.hex, kept as upstream)
with our patches applied. Each patch checks the original word first.

  0x420, 0x4F6  flags OR F000h -> OR F002h when flags are pushed (PUSHF at 0x420; interrupt
                entry for INT n / INT 3 / INTO / divide error at 0x4F6). An 8088 always
                pushes bit 1 set; MCL86 keeps an internal temporary in that bit, which
                SingleStepTests catch on every PUSHF and INT.
"""
PATCHES = [
    (0x420, 0x5F8FF000, 0x5F8FF002),
    (0x4F6, 0x5F8FF000, 0x5F8FF002),
]
src = "rtl/mcl86/ucode_v4.hex"
dst = "rtl/mcl86/ucode_oc.hex"
w = [int(x, 16) for x in open(src)]
assert len(w) == 4096
for addr, old, new in PATCHES:
    assert w[addr] == old, f"{addr:03x}: expected {old:08x}, found {w[addr]:08x}"
    w[addr] = new
open(dst, "w").write("\n".join(f"{x:08x}" for x in w) + "\n")
print(f"{dst}: {len(PATCHES)} patches")
