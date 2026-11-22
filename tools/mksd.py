#!/usr/bin/env python3
"""Put onechip8088 firmware into an SD card image's MBR gap (sectors 1-62).

  tools/mksd.py IMAGE [-o sdcard.img]     ELKS (or any) hard-disk image -> card image
  tools/mksd.py --blob fw.bin             just the firmware sectors (LBA 1 onwards)

Layout (read by fw/sdboot.asm):
  LBA 1      header: 'OC86FW1',0; entry count (word) at 8; entries from 16, 8 bytes each:
             LBA (dword), sectors (byte), 0, load segment (word)
  LBA 2-5    fw/build/sdrom.bin   (INT 13h on the SD card) -> C800:0000
  LBA 6-37   fw/build/bios.bin    (16 KB)                  -> FC00:0000
The first partition must start at LBA 38 or later (ELKS images start at 63).
"""
import argparse, os, struct, sys

HERE = os.path.dirname(os.path.abspath(__file__))
FW = os.path.join(HERE, "..", "fw", "build")


def blob():
    rom = open(os.path.join(FW, "sdrom.bin"), "rb").read()
    bios = open(os.path.join(FW, "bios.bin"), "rb").read()
    assert rom[:2] == b"\x55\xAA" and len(rom) == 2048, "build fw/ first (make -C fw)"
    assert len(bios) == 16384, "build fw/ first (make -C fw)"
    entries = [(2, len(rom) // 512, 0xC800), (6, len(bios) // 512, 0xFC00)]
    hdr = b"OC86FW1\0" + struct.pack("<H", len(entries)) + bytes(6)
    for lba, n, seg in entries:
        hdr += struct.pack("<IBBH", lba, n, 0, seg)
    hdr = hdr.ljust(512, b"\0")
    return hdr + rom + bios                     # LBA 1 .. 37


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("image", nargs="?")
    ap.add_argument("-o", "--out", default="sdcard.img")
    ap.add_argument("--blob")
    a = ap.parse_args()
    fw = blob()
    nsec = len(fw) // 512
    if a.blob:
        open(a.blob, "wb").write(fw)
        print(f"{a.blob}: {nsec} sectors for LBA 1-{nsec}")
        return
    if not a.image:
        ap.error("an image, or --blob")
    d = bytearray(open(a.image, "rb").read())
    if d[510:512] != b"\x55\xAA":
        sys.exit(f"{a.image}: no MBR signature")
    starts = [struct.unpack("<I", d[446 + 16 * i + 8:446 + 16 * i + 12])[0]
              for i in range(4) if d[446 + 16 * i + 4]]
    if starts and min(starts) <= nsec:
        sys.exit(f"{a.image}: a partition starts at LBA {min(starts)}, inside the firmware area")
    if any(d[512:512 * (1 + nsec)]):
        sys.exit(f"{a.image}: sectors 1-{nsec} aren't empty")
    d[512:512 * (1 + nsec)] = fw
    open(a.out, "wb").write(d)
    print(f"{a.out}: {len(d)} bytes; firmware in LBA 1-{nsec}, first partition at LBA {min(starts) if starts else '-'}")


if __name__ == "__main__":
    main()
