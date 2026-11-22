#!/usr/bin/env python3
"""Build rtl/video/font_cp437.hex (256 glyphs x 16 rows, one byte per line, bit 7 = leftmost)
from Debian console-setup's PSF fonts, matched through their Unicode tables.

Each glyph comes from the first font that has it: the *-VGA16 family (all drawn from
u_vga16.bdf, MIT-style license, Copyright 2000-2001 Dmitry Bolkhovityanov), then *-Fixed16
(public domain). The script prints which font supplied how many glyphs.

CP437 order: Python's cp437 codec for 0x20-0x7E and 0x80-0xFF, the classic IBM graphic glyphs
for 0x01-0x1F and 0x7F, blank for 0x00. Usage: tools/mkfont.py [out.hex]
"""
import glob, gzip, struct, sys

GRAPHIC = [0x0000, 0x263A, 0x263B, 0x2665, 0x2666, 0x2663, 0x2660, 0x2022, 0x25D8, 0x25CB,
           0x25D9, 0x2642, 0x2640, 0x266A, 0x266B, 0x263C, 0x25BA, 0x25C4, 0x2195, 0x203C,
           0x00B6, 0x00A7, 0x25AC, 0x21A8, 0x2191, 0x2193, 0x2192, 0x2190, 0x221F, 0x2194,
           0x25B2, 0x25BC]


def cp437_unicode(c):
    if c < 0x20:
        return GRAPHIC[c]
    if c == 0x7F:
        return 0x2302
    return ord(bytes([c]).decode("cp437"))


def load_psf(path):
    d = gzip.open(path).read() if path.endswith(".gz") else open(path, "rb").read()
    if d[:2] == b"\x36\x04":                                        # PSF1
        mode, h = d[2], d[3]
        n = 512 if mode & 1 else 256
        glyphs = [d[4 + i * h:4 + (i + 1) * h] for i in range(n)]
        table, pos = {}, 4 + n * h
        if mode & 2:
            for g in range(n):
                while True:
                    u = struct.unpack_from("<H", d, pos)[0]; pos += 2
                    if u == 0xFFFF:
                        break
                    if u != 0xFFFE:
                        table.setdefault(u, g)
        return glyphs, h, 8, table
    magic, ver, hsz, flags, n, gsz, h, w = struct.unpack_from("<8I", d)   # PSF2
    assert magic == 0x864AB572, "not a PSF font"
    glyphs = [d[hsz + i * gsz:hsz + (i + 1) * gsz] for i in range(n)]
    table, pos = {}, hsz + n * gsz
    if flags & 1:
        for g in range(n):
            while d[pos] != 0xFF:
                if d[pos] == 0xFE:                                  # sequences: skip
                    pos += 1
                    continue
                b = d[pos]
                ln = 1 if b < 0x80 else 2 if b < 0xE0 else 3 if b < 0xF0 else 4
                table.setdefault(ord(d[pos:pos + ln].decode("utf-8")), g)
                pos += ln
            pos += 1
    return glyphs, h, w, table


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else "rtl/video/font_cp437.hex"
    d = "/usr/share/consolefonts/"
    # General-purpose fonts first: language-specific ones map some codepoints (e.g. double-line
    # box drawing) onto approximate glyphs in their Unicode tables.
    first = [d + n for n in ("FullGreek-VGA16.psf.gz", "FullCyrSlav-VGA16.psf.gz",
                             "Uni2-VGA16.psf.gz", "Uni1-VGA16.psf.gz", "Lat15-VGA16.psf.gz",
                             "Lat2-VGA16.psf.gz", "Lat7-VGA16.psf.gz")]
    rest = sorted(set(glob.glob(d + "*-VGA16.psf.gz")) - set(first))
    srcs = first + rest + sorted(glob.glob(d + "*-Fixed16.psf.gz"))
    fonts = []
    for f in srcs:
        glyphs, h, w, table = load_psf(f)
        if (h, w) == (16, 8):
            fonts.append((f.split("/")[-1], glyphs, table))
    rows, missing, used = [], [], {}
    for c in range(256):
        u = cp437_unicode(c)
        g = bytes(16)
        if u:
            for name, glyphs, table in fonts:
                if u in table:
                    g = glyphs[table[u]]
                    used[name] = used.get(name, 0) + 1
                    break
            else:
                missing.append(f"{c:02X}(U+{u:04X})")
        rows += list(g[:16])
    with open(out, "w") as f:
        f.write("\n".join(f"{b:02x}" for b in rows) + "\n")
    print(f"{out}: 256 glyphs; sources {used}; missing: {', '.join(missing) or 'none'}")


if __name__ == "__main__":
    main()
