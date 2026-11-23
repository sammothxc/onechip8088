#!/bin/sh
# Build the system BIOS: Sergey Kiselev's 8088_bios (GPL-3.0, github.com/skiselev/8088_bios),
# Book8088 profile (XT-class, 16 KB at F000:C000, PIT-polled delays, no RTC), patched for no
# floppy drives. The source is fetched into ~/.cache, not vendored, until this repo picks a
# license. Output: fw/build/bios.bin (16384 bytes, loads at physical FC000).
set -e
REV=${BIOS_REV:-ce2ac99}
SRC=${HOME}/.cache/onechip8088/8088_bios
OUT=$(cd "$(dirname "$0")" && pwd)/build
[ -d "$SRC" ] || git clone -q https://github.com/skiselev/8088_bios.git "$SRC"
git -C "$SRC" fetch -q --depth 50 origin 2>/dev/null || true
git -C "$SRC" checkout -q "$REV"
mkdir -p "$OUT"
rm -rf "$OUT/bios-src" && cp -r "$SRC/src" "$OUT/bios-src"
cd "$OUT/bios-src"
sed -i 's/^%define DEFAULT_FLOPPIES 44h/%define DEFAULT_FLOPPIES 00h/' config.inc
grep -q '^%define DEFAULT_FLOPPIES 00h' config.inc
# onechip8088 has RAM up to the CGA text at B8000: 736 KB conventional (A0000-B7FFF is free)
sed -i 's/^%define MAX_RAM_SIZE\t640/%define MAX_RAM_SIZE\t736/' config.inc
grep -q '^%define MAX_RAM_SIZE.736' config.inc
nasm -DMACHINE_BOOK8088 -O9 -f bin -o ../bios.bin -l ../bios.lst bios.asm 2>&1 | grep -v "Inserting" || true
cd .. && test "$(stat -c %s bios.bin)" -eq 16384
echo "fw/build/bios.bin: $(sha256sum bios.bin | cut -c1-16)... (8088_bios $REV, Book8088, no floppies)"
