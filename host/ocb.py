#!/usr/bin/env python3
"""Host side of the onechip8088 debug bridge (docs/link-protocol.md), over the ESP-01S bridge.

  ocb.py ping                         identify the bitstream, show the link rate
  ocb.py read ADDR LEN                hex dump of LEN bytes of SDRAM at byte address ADDR
  ocb.py write ADDR HEXBYTES          e.g. ocb.py write 0x100 "de ad be ef"
  ocb.py load ADDR FILE               copy a file into SDRAM, then read it back to verify
  ocb.py dump ADDR LEN FILE           copy SDRAM into a file
  ocb.py memtest [--start W] [--count W] [--seed S]
                                      the FPGA fills and checks SDRAM itself (default: all 32 MB)
  ocb.py hosttest [-n BYTES]          random bytes written and read back through the link
  ocb.py baud RATE                    move both ends to RATE (FPGA first; it reverts by itself)
  ocb.py screen                       print the 80x25 text screen (from VRAM)
  ocb.py text ROW COL STRING [--attr 0x1F]
                                      write text to the screen (CP437; \\xNN escapes work)
  ocb.py cls [--attr 0x07]            clear the screen

Address spaces (high byte of ADDR): 0x00 SDRAM, 0x01 VRAM, 0x02 video registers.

Numbers accept 0x prefixes. Changing the rate also changes the ESP's UART over HTTP, which needs
ONECHIP_OTA_PASS. Standard library only; import it to script the bridge from Python.
"""
import argparse
import base64
import os
import random
import socket
import struct
import sys
import time
import urllib.request

FPGA_CLK_DEFAULT = 42_954_540
ESP_CLK = 80_000_000
ESP_MAX_BAUD = 3_000_000
DIV_MIN = 16
BOOT_BAUD = 115_200

OP_PING, OP_READ, OP_WRITE, OP_MEMTEST, OP_BAUD = range(5)
STATUS = {0: "ok", 1: "bad opcode", 2: "bad length", 3: "bad argument", 4: "SDRAM not ready"}
MAX_WRITE = 480                     # the FPGA's frame buffer is 512 bytes
MAX_READ = 4096
SDRAM_WORDS = 1 << 24
VRAM = 0x01000000
VREGS = 0x02000000
COLS, ROWS = 80, 25

END, ESC, ESC_END, ESC_ESC = 0xC0, 0xDB, 0xDC, 0xDD


def crc16(data, crc=0xFFFF):
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def slip(payload):
    out = bytearray([END])
    for b in payload:
        out += {END: bytes([ESC, ESC_END]), ESC: bytes([ESC, ESC_ESC])}.get(b, bytes([b]))
    out.append(END)
    return bytes(out)


class BridgeError(Exception):
    pass


class Bridge:
    def __init__(self, host="onechip-esp.local", port=2323):
        self.ip = socket.gethostbyname(host)
        self.sock = socket.create_connection((self.ip, port), timeout=5)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.rx = bytearray()
        self.frame = bytearray()
        self.esc = False
        self.tag = random.randrange(256)
        self.baud = BOOT_BAUD
        self.clk = FPGA_CLK_DEFAULT

    # -------------------------------------------------------------- framing
    def _frames(self, deadline):
        """Yield decoded, CRC-checked payloads until the deadline."""
        while True:
            while self.rx:
                b = self.rx.pop(0)
                if b == END:
                    f, self.frame, self.esc = bytes(self.frame), bytearray(), False
                    if len(f) >= 6 and crc16(f) == 0:
                        yield f[:-2]
                elif b == ESC:
                    self.esc = True
                else:
                    if self.esc:
                        b = {ESC_END: END, ESC_ESC: ESC}.get(b, b)
                        self.esc = False
                    self.frame.append(b)
            left = deadline - time.monotonic()
            if left <= 0:
                return
            self.sock.settimeout(left)
            try:
                chunk = self.sock.recv(65536)
            except socket.timeout:
                return
            if not chunk:
                raise BridgeError("bridge closed the connection (another client took over?)")
            self.rx += chunk

    def transact(self, op, args=b"", reply_bytes=0, timeout=None, tries=3):
        """Send one request; return the response body. Retries on silence (lost/corrupt frames)."""
        if timeout is None:
            timeout = 1.0 + 12.0 * (len(args) + reply_bytes + 16) / self.baud
        for _ in range(tries):
            self.tag = (self.tag + 1) & 0xFF
            req = bytes([0, op, self.tag]) + args
            self.sock.sendall(slip(req + struct.pack(">H", crc16(req))))
            for f in self._frames(time.monotonic() + timeout):
                if f[0] == 0 and f[1] == (op | 0x80) and f[2] == self.tag:
                    if f[3] != 0:
                        raise BridgeError(f"op {op}: {STATUS.get(f[3], f[3])}")
                    return f[4:]
        raise BridgeError(f"op {op}: no response after {tries} tries")

    def drain(self, quiet=0.2):
        for _ in self._frames(time.monotonic() + quiet):
            pass
        self.rx.clear()
        self.frame.clear()

    # -------------------------------------------------------------- operations
    def ping(self):
        b = self.transact(OP_PING, reply_bytes=13)
        if b[:4] != b"OC86":
            raise BridgeError(f"unexpected ping reply {b!r}")
        info = {"proto": b[4], "design": b[5], "clk": struct.unpack(">I", b[6:10])[0],
                "div": struct.unpack(">H", b[10:12])[0], "sdram_ready": bool(b[12] & 1),
                "trial": bool(b[12] & 2)}
        self.clk = info["clk"]
        self.baud = self.clk / info["div"]
        return info

    def read(self, addr, n):
        out = bytearray()
        while n:
            k = min(n, MAX_READ)
            out += self.transact(OP_READ, struct.pack(">IH", addr, k), reply_bytes=k)
            addr += k
            n -= k
        return bytes(out)

    def write(self, addr, data):
        for i in range(0, len(data), MAX_WRITE):
            self.transact(OP_WRITE, struct.pack(">I", addr + i) + data[i:i + MAX_WRITE])

    def memtest(self, start=0, count=SDRAM_WORDS, seed=0x1D0C):
        # ~10 SDRAM clocks per word per pass, two passes, plus margin
        t = 5.0 + count * 2 * 12 / self.clk
        b = self.transact(OP_MEMTEST, struct.pack(">IIH", start, count, seed), reply_bytes=12,
                          timeout=t, tries=1)
        errors, first, exp, got = struct.unpack(">IIHH", b)
        return errors, first, exp, got


# ------------------------------------------------------------------ baud changes (ESP + FPGA)
class Esp:
    def __init__(self, host, password):
        self.host, self.password = host, password

    def _get(self, path, auth=False):
        req = urllib.request.Request(f"http://{self.host}{path}")
        if auth:
            if not self.password:
                sys.exit("set ONECHIP_OTA_PASS (the ESP's OTA_PASS) to change the baud rate")
            tok = base64.b64encode(f"admin:{self.password}".encode()).decode()
            req.add_header("Authorization", "Basic " + tok)
        with urllib.request.urlopen(req, timeout=5) as r:
            return r.read().decode().strip()

    def baud(self):
        return int(self._get("/baud"))

    def set_baud(self, b):
        return int(self._get(f"/baud?set={b}", auth=True))


def set_baud(br, esp, target):
    div = round(br.clk / target)
    if br.clk / div > ESP_MAX_BAUD:
        div += 1
    if div < DIV_MIN:
        print(f"{target:,}: too fast (div {div} < {DIV_MIN})")
        return False
    fpga = br.clk / div
    esp_req = round(fpga)
    esp_actual = ESP_CLK / (ESP_CLK // esp_req)
    print(f"-> {target:,}: FPGA div {div} = {fpga:,.0f}, ESP {esp_actual:,.0f} "
          f"({(esp_actual - fpga) / fpga * 100:+.2f}%)")
    old_esp = esp.baud()
    old_baud = br.baud
    br.transact(OP_BAUD, struct.pack(">H", div))        # answered at the old rate
    time.sleep(0.05)
    esp.set_baud(esp_req)
    time.sleep(0.2)
    br.drain()
    br.baud = fpga
    try:
        info = br.ping()                                # first good frame commits the rate
        if info["div"] == div and not info["trial"]:
            return True
    except BridgeError:
        pass
    print("   no answer at the new rate; restoring the ESP and waiting for the FPGA to revert")
    esp.set_baud(old_esp)
    br.baud = old_baud
    time.sleep(3.5)
    br.drain()
    br.ping()
    return False


# ------------------------------------------------------------------ CLI
def num(s):
    return int(s, 0)


def hexdump(addr, data):
    for i in range(0, len(data), 16):
        row = data[i:i + 16]
        hx = " ".join(f"{b:02x}" for b in row)
        asc = "".join(chr(b) if 32 <= b < 127 else "." for b in row)
        print(f"{addr + i:07x}  {hx:<47}  {asc}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="onechip-esp.local")
    ap.add_argument("--port", type=int, default=2323)
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("ping")
    p = sub.add_parser("read"); p.add_argument("addr", type=num); p.add_argument("len", type=num)
    p = sub.add_parser("write"); p.add_argument("addr", type=num); p.add_argument("hex")
    p = sub.add_parser("load"); p.add_argument("addr", type=num); p.add_argument("file")
    p = sub.add_parser("dump"); p.add_argument("addr", type=num); p.add_argument("len", type=num)
    p.add_argument("file")
    p = sub.add_parser("memtest")
    p.add_argument("--start", type=num, default=0, help="first 16-bit word")
    p.add_argument("--count", type=num, default=SDRAM_WORDS, help="words (default all 32 MB)")
    p.add_argument("--seed", type=num, default=0x1D0C)
    p = sub.add_parser("hosttest"); p.add_argument("-n", type=num, default=16384)
    p.add_argument("--addr", type=num, default=0x10000)
    p = sub.add_parser("baud"); p.add_argument("rate", type=int)
    sub.add_parser("screen")
    p = sub.add_parser("text"); p.add_argument("row", type=int); p.add_argument("col", type=int)
    p.add_argument("string"); p.add_argument("--attr", type=num, default=0x07)
    p = sub.add_parser("cls"); p.add_argument("--attr", type=num, default=0x07)
    a = ap.parse_args()

    br = Bridge(a.host, a.port)
    try:
        info = br.ping()
    except BridgeError as e:
        sys.exit(f"no answer from the bridge ({e}). Is the probe bitstream loaded?")

    if a.cmd == "ping":
        print(f"onechip8088 bridge: proto {info['proto']}, design {info['design']}, "
              f"clk {info['clk']:,} Hz, link {br.baud:,.0f} baud (div {info['div']})"
              f"{', TRIAL' if info['trial'] else ''}, SDRAM {'ready' if info['sdram_ready'] else 'NOT ready'}")
    elif a.cmd == "read":
        hexdump(a.addr, br.read(a.addr, a.len))
    elif a.cmd == "write":
        br.write(a.addr, bytes.fromhex(a.hex))
    elif a.cmd == "load":
        data = open(a.file, "rb").read()
        t0 = time.monotonic()
        br.write(a.addr, data)
        back = br.read(a.addr, len(data))
        dt = time.monotonic() - t0
        print(f"loaded {len(data)} bytes at {a.addr:#x}: "
              f"{'verified' if back == data else 'VERIFY FAILED'} ({dt:.1f} s)")
        sys.exit(0 if back == data else 1)
    elif a.cmd == "dump":
        open(a.file, "wb").write(br.read(a.addr, a.len))
    elif a.cmd == "memtest":
        t0 = time.monotonic()
        errors, first, exp, got = br.memtest(a.start, a.count, a.seed)
        dt = time.monotonic() - t0
        mb = a.count * 2 / (1 << 20)
        if errors == 0:
            print(f"memtest {mb:g} MB from word {a.start:#x}: OK, 0 errors ({dt:.1f} s)")
        else:
            print(f"memtest {mb:g} MB: {errors} bad words; first at word {first:#08x} "
                  f"(byte {first * 2:#09x}): expected {exp:04x}, got {got:04x} "
                  f"(xor {exp ^ got:04x}) ({dt:.1f} s)")
        sys.exit(0 if errors == 0 else 1)
    elif a.cmd == "hosttest":
        data = random.randbytes(a.n)
        t0 = time.monotonic()
        br.write(a.addr, data)
        t1 = time.monotonic()
        back = br.read(a.addr, a.n)
        t2 = time.monotonic()
        bad = sum(x != y for x, y in zip(data, back))
        print(f"hosttest {a.n} bytes at {a.addr:#x}: {'OK' if bad == 0 else f'{bad} BAD'}; "
              f"write {a.n / (t1 - t0) / 1024:.1f} KiB/s, read {a.n / (t2 - t1) / 1024:.1f} KiB/s")
        sys.exit(0 if bad == 0 else 1)
    elif a.cmd == "screen":
        start = struct.unpack("<H", br.read(VREGS, 2))[0] & 0x7FF
        cells = br.read(VRAM, 4096)
        for r in range(ROWS):
            row = bytes(cells[((start + r * COLS + c) & 0x7FF) * 2] for c in range(COLS))
            print(row.decode("cp437").translate({i: "." for i in range(32)}).rstrip())
    elif a.cmd == "text":
        raw = a.string.encode("latin-1", "backslashreplace").decode("unicode_escape")
        data = bytearray()
        for ch in raw:
            data += bytes([ord(ch) if ord(ch) < 256 else 0x3F, a.attr])
        br.write(VRAM + (a.row * COLS + a.col) * 2, bytes(data))
    elif a.cmd == "cls":
        br.write(VRAM, bytes([0x20, a.attr]) * (COLS * ROWS))
    elif a.cmd == "baud":
        esp = Esp(br.ip, os.environ.get("ONECHIP_OTA_PASS"))
        ok = set_baud(br, esp, a.rate)
        info = br.ping()
        print(f"link now {br.baud:,.0f} baud (div {info['div']})")
        sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
