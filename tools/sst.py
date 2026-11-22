#!/usr/bin/env python3
"""SingleStepTests 8088 (v2, MIT, github.com/SingleStepTests/8088) -> vectors for sim/cpu/tb_sst.v.

  tools/sst.py gen [-n N] [--only 00,8B,F6.4,...] [-o sim/build/sst.vec]

Downloads the per-opcode .json.gz files once into ~/.cache/onechip8088/sst/, samples N tests
from each (fixed seed), and writes one text block per test:

  T <file> <index> <name>
  P <dispatches before the end>   prefixes + 1 (the testbench stops at the next NOP dispatch)
  K <flags mask>                  from metadata.json (undefined flags are masked)
  M <addr> <byte>                 initial memory, plus our loader and reset vector
  R ax bx cx dx sp bp si di cs ds es ss ip flags     expected final registers
  F <addr> <byte>                 expected final memory
  E

Each test starts from a reset. The reset vector jumps to a loader that sets every register with
MOV / POPF (no flag side effects) and far-jumps to the test's CS:IP. The loader goes into a
256-byte window that the test doesn't touch. Skipped: HLT, IN (no port data in the vectors), and
tests whose memory overlaps the reset vector.
"""
import argparse, gzip, json, os, random, struct, sys, time, urllib.error, urllib.request

BASE = "https://raw.githubusercontent.com/SingleStepTests/8088/main/v2/"
CACHE = os.path.expanduser("~/.cache/onechip8088/sst")
PREFIXES = {0x26, 0x2E, 0x36, 0x3E, 0xF0, 0xF2, 0xF3}
SKIP = {"F4", "E4", "E5", "EC", "ED"}          # HLT, IN
REGS = ["ax", "bx", "cx", "dx", "sp", "bp", "si", "di", "cs", "ds", "es", "ss", "ip", "flags"]


def fetch(name):
    os.makedirs(CACHE, exist_ok=True)
    path = os.path.join(CACHE, name)
    if not os.path.exists(path):
        print(f"  downloading {name}", file=sys.stderr)
        tmp = path + ".part"
        for attempt in range(5):
            try:
                with urllib.request.urlopen(BASE + name, timeout=60) as r, open(tmp, "wb") as f:
                    f.write(r.read())
                break
            except urllib.error.HTTPError:
                raise
            except (urllib.error.URLError, OSError) as e:
                if attempt == 4:
                    raise
                print(f"  retrying {name}: {e}", file=sys.stderr)
                time.sleep(2 * (attempt + 1))
        os.rename(tmp, path)
    return path


def flags_mask(meta, fname):
    op, _, reg = fname.partition(".")
    e = meta["opcodes"].get(op, {})
    if reg:
        e = e.get("reg", {}).get(reg, {})
    return e.get("flags-mask", 0xFFFF), e.get("status", "normal")


def loader(t, base):
    r = t["initial"]["regs"]
    seg = base >> 4
    w = lambda v: struct.pack("<H", v & 0xFFFF)
    code = b""
    code += b"\xB8" + w(seg) + b"\x8E\xD0"           # mov ax, seg ; mov ss, ax
    code += b"\xBC" + w(0x00F0)                      # mov sp, 0F0h
    code += b"\xB8" + w(r["flags"]) + b"\x50\x9D"    # mov ax, flags ; push ax ; popf
    code += b"\xB8" + w(r["ds"]) + b"\x8E\xD8"       # ds
    code += b"\xB8" + w(r["es"]) + b"\x8E\xC0"       # es
    code += b"\xB8" + w(r["ss"]) + b"\x8E\xD0"       # ss
    code += b"\xBC" + w(r["sp"])                     # sp
    for op, reg in ((0xBB, "bx"), (0xB9, "cx"), (0xBA, "dx"), (0xBD, "bp"), (0xBE, "si"), (0xBF, "di")):
        code += bytes([op]) + w(r[reg])
    code += b"\xB8" + w(r["ax"])
    code += b"\xEA" + w(r["ip"]) + w(r["cs"])        # jmp far cs:ip
    return code


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["gen"])
    ap.add_argument("-n", type=int, default=25)
    ap.add_argument("--only")
    ap.add_argument("-o", default="sim/build/sst.vec")
    ap.add_argument("--seed", type=int, default=8088)
    ap.add_argument("--pick", help="FILE:INDEX[,FILE:INDEX...] specific tests instead of a sample")
    a = ap.parse_args()

    meta = json.load(open(fetch("metadata.json")))
    names = []
    for op, e in sorted(meta["opcodes"].items()):
        if "reg" in e:
            names += [f"{op}.{r}" for r in sorted(e["reg"])]
        else:
            names.append(op)
    picks_by = {}
    if a.pick:
        for fi in a.pick.split(","):
            f, i = fi.split(":")
            picks_by.setdefault(f.upper(), []).append(int(i))
        a.only = ",".join(picks_by)
    if a.only:
        want = set(a.only.upper().split(","))
        names = [n for n in names if n in want or n.split(".")[0] in want]
    rng = random.Random(a.seed)
    os.makedirs(os.path.dirname(a.o) or ".", exist_ok=True)
    total = skipped = 0
    with open(a.o, "w") as out:
        for name in names:
            mask, status = flags_mask(meta, name)
            if name.split(".")[0] in SKIP or status in ("prefix", "fpu", "undefined", "undocumented-skip"):
                continue
            try:
                tests = json.load(gzip.open(fetch(name + ".json.gz")))
            except urllib.error.HTTPError:
                continue                                  # no file for this one
            picks = picks_by.get(name) or rng.sample(range(len(tests)), min(a.n, len(tests)))
            for idx in picks:
                t = tests[idx]
                used = {addr for addr, _ in t["initial"]["ram"]} | {addr for addr, _ in t["final"]["ram"]}
                if any(0xFFFF0 + i in used for i in range(5)):
                    skipped += 1
                    continue
                base = next(b for b in range(0x00400, 0x100000, 0x10000)
                            if not any(b <= u < b + 0x100 for u in used))
                ld = loader(t, base)
                k = 0
                while t["bytes"][k] in PREFIXES:
                    k += 1
                fin = dict(t["initial"]["regs"]); fin.update(t["final"]["regs"])
                out.write(f"T {name} {idx} {t['name'].replace(' ', '_')}\n")
                out.write(f"P {k + 1:x}\nK {mask:04x}\n")
                for addr, v in t["initial"]["ram"]:
                    out.write(f"M {addr:05x} {v:02x}\n")
                for i, v in enumerate(ld):
                    out.write(f"M {base + i:05x} {v:02x}\n")
                for i, v in enumerate(b"\xEA" + struct.pack("<HH", 0, base >> 4)):
                    out.write(f"M {0xFFFF0 + i:05x} {v:02x}\n")
                out.write("R " + " ".join(f"{fin[r]:04x}" for r in REGS) + "\n")
                for addr, v in t["final"]["ram"]:
                    out.write(f"F {addr:05x} {v:02x}\n")
                out.write("E\n")
                total += 1
        out.write("Z\n")
    print(f"{a.o}: {total} tests from {len(names)} files ({skipped} skipped: reset-vector overlap)")


if __name__ == "__main__":
    main()
