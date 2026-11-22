#!/usr/bin/env python3
"""Set an option ROM's last byte so all bytes sum to 0 (mod 256). Usage: romsum.py file.bin"""
import sys
p = sys.argv[1]
d = bytearray(open(p, "rb").read())
assert d[:2] == b"\x55\xAA" and len(d) == d[2] * 512, "not an option ROM image"
d[-1] = (-sum(d[:-1])) & 0xFF
open(p, "wb").write(d)
print(f"{p}: {len(d)} bytes, checksum byte {d[-1]:02x}")
