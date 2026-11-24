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
  ocb.py keys [--seconds S]           show keystrokes (scan code set 2, decoded) as they arrive
  ocb.py board                        DIP switches, POST code, LED mode, keyboard FIFO
  ocb.py leds VALUE|status|post       drive the 8 LEDs from VALUE, or back to status / POST code
  ocb.py post VALUE                   set the POST code (the CPU will own it via port 80h)
  ocb.py boot [--disk IMG] [--baud B] load the BIOS and link-disk ROM, start the 8088, serve its
                                      disk from IMG and bridge COM1 to this terminal (soc bitstream)
  ocb.py serve [--disk IMG]           keep serving a running 8088 (disk + COM1), no reload
  ocb.py cpu stop|run|where           hold or release the 8088, or sample its CS:IP
  ocb.py sdflash [--image IMG [--base OLD]]
                                      hold the 8088 and write the firmware (tools/mksd.py layout)
                                      into the card's MBR gap; with --image, first the image's
                                      non-empty sectors; with --base (the image last written),
                                      also the sectors that were non-empty in that one
  ocb.py sdboot [--cc N]              reset the 8088 into the boot ROM (boots from the SD card,
                                      as at power-up); then COM1 console like serve
  ocb.py sdinfo                       initialize the SD card; type, capacity, CID
  ocb.py sdread LBA [-n N] [-o FILE]  read sectors (hex dump, or to a file)
  ocb.py sdtest [--lba L] [-n N]      write test patterns to N sectors, verify, restore the
                                      original contents (default: 8 sectors at 90% of the card)

Address spaces (high byte of ADDR): 0x00 SDRAM, 0x01 VRAM, 0x02 video registers, 0x03 board.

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

OP_PING, OP_READ, OP_WRITE, OP_MEMTEST, OP_BAUD, OP_SPI = range(6)
STATUS = {0: "ok", 1: "bad opcode", 2: "bad length", 3: "bad argument", 4: "SDRAM not ready",
          5: "timeout"}
SPI_CS, SPI_CS_AFTER, SPI_SKIP = 1, 2, 4
SPI_DIV_INIT = 54                   # 42.95 MHz / 108 = 398 kHz (SD init must be <= 400 kHz)
SPI_DIV_FAST = 2                    # 10.7 MHz
MAX_WRITE = 480                     # the FPGA's frame buffer is 512 bytes
MAX_READ = 4096
SDRAM_WORDS = 1 << 24
VRAM = 0x01000000
VREGS = 0x02000000
BOARD = 0x03000000
KB_POP = BOARD + 0x100

# Scan code set 2 (what the OneChipBook's keyboard MCU sends) -> key names, for display.
SET2 = {0x1C: "A", 0x32: "B", 0x21: "C", 0x23: "D", 0x24: "E", 0x2B: "F", 0x34: "G", 0x33: "H",
        0x43: "I", 0x3B: "J", 0x42: "K", 0x4B: "L", 0x3A: "M", 0x31: "N", 0x44: "O", 0x4D: "P",
        0x15: "Q", 0x2D: "R", 0x1B: "S", 0x2C: "T", 0x3C: "U", 0x2A: "V", 0x1D: "W", 0x22: "X",
        0x35: "Y", 0x1A: "Z", 0x45: "0", 0x16: "1", 0x1E: "2", 0x26: "3", 0x25: "4", 0x2E: "5",
        0x36: "6", 0x3D: "7", 0x3E: "8", 0x46: "9", 0x0E: "`", 0x4E: "-", 0x55: "=", 0x5D: "\\",
        0x66: "Backspace", 0x29: "Space", 0x0D: "Tab", 0x58: "CapsLock", 0x12: "LShift",
        0x14: "LCtrl", 0x11: "LAlt", 0x59: "RShift", 0x5A: "Enter", 0x76: "Esc", 0x05: "F1",
        0x06: "F2", 0x04: "F3", 0x0C: "F4", 0x03: "F5", 0x0B: "F6", 0x83: "F7", 0x0A: "F8",
        0x01: "F9", 0x09: "F10", 0x78: "F11", 0x07: "F12", 0x7E: "ScrollLock", 0x54: "[",
        0x5B: "]", 0x4C: ";", 0x52: "'", 0x41: ",", 0x49: ".", 0x4A: "/", 0x77: "NumLock",
        0x7C: "KP*", 0x7B: "KP-", 0x79: "KP+", 0x71: "KP.", 0x70: "KP0", 0x69: "KP1", 0x72: "KP2",
        0x7A: "KP3", 0x6B: "KP4", 0x73: "KP5", 0x74: "KP6", 0x6C: "KP7", 0x75: "KP8", 0x7D: "KP9"}
SET2_E0 = {0x11: "RAlt", 0x14: "RCtrl", 0x70: "Insert", 0x71: "Delete", 0x6B: "Left",
           0x6C: "Home", 0x69: "End", 0x75: "Up", 0x72: "Down", 0x7D: "PgUp", 0x7A: "PgDn",
           0x74: "Right", 0x4A: "KP/", 0x5A: "KPEnter", 0x1F: "LWin", 0x27: "RWin", 0x2F: "Menu",
           0x7C: "PrtSc", 0x12: "(PrtSc shift)"}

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
        self.on_frame = None                    # called with frames that aren't our answers

    # -------------------------------------------------------------- framing
    def _frames(self, deadline):
        """Yield decoded, CRC-checked payloads until the deadline."""
        while True:
            while self.rx:
                b = self.rx.pop(0)
                if b == END:
                    f, self.frame, self.esc = bytes(self.frame), bytearray(), False
                    if len(f) >= 4 and crc16(f) == 0:   # a COM1 frame: channel, 1+ bytes, CRC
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
                if len(f) >= 4 and f[0] == 0 and f[1] == (op | 0x80) and f[2] == self.tag:
                    if f[3] != 0:
                        raise BridgeError(f"op {op}: {STATUS.get(f[3], f[3])}")
                    return f[4:]
                if self.on_frame:
                    self.on_frame(f)
        raise BridgeError(f"op {op}: no response after {tries} tries")

    def poll(self, timeout=0.0):
        """Deliver unsolicited frames (COM1 output) that have arrived."""
        for f in self._frames(time.monotonic() + timeout):
            if self.on_frame:
                self.on_frame(f)

    def com_send(self, data):
        for i in range(0, len(data), 64):
            chunk = b"\x01" + data[i:i + 64]
            self.sock.sendall(slip(chunk + struct.pack(">H", crc16(chunk))))

    def drain(self, quiet=0.2):
        for f in self._frames(time.monotonic() + quiet):
            if self.on_frame and f[:1] == b"\x01":
                self.on_frame(f)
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

    def spi(self, tx=b"", count=None, cs=True, cs_after=True, skip=None, div=SPI_DIV_FAST):
        """Exchange bytes on the SD card's SPI bus. tx is padded with FF up to count. With
        skip=V, clock FF until a byte != V arrives, then return it and count-1 more bytes."""
        if count is None:
            count = len(tx)
        flags = (SPI_CS if cs else 0) | (SPI_CS_AFTER if cs_after else 0) | (SPI_SKIP if skip is not None else 0)
        args = struct.pack(">BBBH", flags, 0xFF if skip is None else skip, div, count) + tx
        return self.transact(OP_SPI, args, reply_bytes=count,
                             timeout=None if skip is None else 5.0)

    def memtest(self, start=0, count=SDRAM_WORDS, seed=0x1D0C):
        # ~10 SDRAM clocks per word per pass, two passes, plus margin
        t = 5.0 + count * 2 * 12 / self.clk
        b = self.transact(OP_MEMTEST, struct.pack(">IIH", start, count, seed), reply_bytes=12,
                          timeout=t, tries=1)
        errors, first, exp, got = struct.unpack(">IIHH", b)
        return errors, first, exp, got


# ------------------------------------------------------------------ SD card over the bridge's SPI
class SdError(Exception):
    pass


def crc7(data):
    crc = 0
    for b in data:
        for i in range(7, -1, -1):
            crc <<= 1
            if ((crc >> 7) ^ (b >> i)) & 1:
                crc ^= 0x09
            crc &= 0x7F
    return (crc << 1) | 1


class SdCard:
    """SPI-mode SD driver, run from the host one bridge request per step. The same sequence
    is what the BIOS option ROM and ELKS's ssd-sd.c will do on the 8088 later."""
    def __init__(self, br):
        self.br = br
        self.div = SPI_DIV_INIT
        self.sdhc = False
        self.version = None

    def cmd(self, idx, arg=0, extra=0, keep=False):
        """Send a command; return (R1, the `extra` bytes after it). CS stays low if keep."""
        c = bytes([0x40 | idx]) + struct.pack(">I", arg)
        c += bytes([crc7(c)])
        self.br.spi(c, div=self.div)
        # Skip mode stops clocking at R1, so the data token of a read can't slip past.
        try:
            rx = self.br.spi(count=1 + extra, skip=0xFF, div=self.div)
        except BridgeError:
            self.release()
            raise SdError(f"CMD{idx}: no response")
        if not keep:
            self.release()
        return rx[0], rx[1:]

    def release(self):
        self.br.spi(count=1, cs=False, cs_after=False, div=self.div)

    def acmd(self, idx, arg=0, extra=0):
        self.cmd(55)
        return self.cmd(idx, arg, extra)

    def init(self):
        self.div = SPI_DIV_INIT
        self.br.spi(count=10, cs=False, cs_after=False, div=self.div)   # >= 74 clocks, CS high
        for _ in range(10):
            r1, _ = self.cmd(0)
            if r1 == 0x01:
                break
        else:
            raise SdError(f"CMD0: card never went idle (R1={r1:#04x}); is a card inserted?")
        r1, r7 = self.cmd(8, 0x1AA, extra=4)
        if r1 & 0x04:
            self.version, hcs = 1, 0
        elif r7[2:] == b"\x01\xaa":
            self.version, hcs = 2, 1 << 30
        else:
            raise SdError(f"CMD8: bad echo {r7.hex()}")
        t0 = time.monotonic()
        while True:
            r1, _ = self.acmd(41, hcs)
            if r1 == 0x00:
                break
            if time.monotonic() - t0 > 2.0:
                raise SdError(f"ACMD41: card stayed busy (R1={r1:#04x})")
        if self.version == 2:
            r1, ocr = self.cmd(58, extra=4)
            self.sdhc = bool(ocr[0] & 0x40)
        if not self.sdhc:
            self.cmd(16, 512)                   # block length 512
        self.div = SPI_DIV_FAST

    def _read_data(self, n):
        """After a command with keep=True: wait for the FE token, return n data bytes."""
        try:
            rx = self.br.spi(count=1 + n + 2, skip=0xFF, cs_after=False, div=self.div)
        except BridgeError as e:
            raise SdError(f"no data token ({e})")
        if rx[0] != 0xFE:
            raise SdError(f"data error token {rx[0]:#04x}")
        return rx[1:1 + n]

    def register(self, idx):                    # CMD9 = CSD, CMD10 = CID
        r1, _ = self.cmd(idx, keep=True)
        if r1:
            self.release()
            raise SdError(f"CMD{idx}: R1={r1:#04x}")
        return self._read_data(16)

    def blocks(self):
        csd = self.register(9)
        if csd[0] >> 6 == 1:                    # CSD v2
            c_size = ((csd[7] & 0x3F) << 16) | (csd[8] << 8) | csd[9]
            return (c_size + 1) * 1024
        read_bl_len = csd[5] & 0x0F
        c_size = ((csd[6] & 0x03) << 10) | (csd[7] << 2) | (csd[8] >> 6)
        mult = ((csd[9] & 0x03) << 1) | (csd[10] >> 7)
        return (c_size + 1) << (mult + 2) << read_bl_len >> 9

    def addr(self, lba):
        return lba if self.sdhc else lba * 512

    def read(self, lba):
        r1, _ = self.cmd(17, self.addr(lba), keep=True)
        if r1:
            self.release()
            raise SdError(f"CMD17 lba {lba}: R1={r1:#04x}")
        return self._read_data(512)

    def write(self, lba, data):
        assert len(data) == 512
        r1, _ = self.cmd(24, self.addr(lba), keep=True)
        if r1:
            self.release()
            raise SdError(f"CMD24 lba {lba}: R1={r1:#04x}")
        block = b"\xff\xfe" + data + b"\xff\xff"    # gap byte, token, data, dummy CRC
        self.br.spi(block[:400], div=self.div)
        rx = self.br.spi(block[400:], count=len(block) - 400 + 1, div=self.div)
        resp = rx[-1] & 0x1F
        if resp != 0x05:
            self.release()
            raise SdError(f"write lba {lba}: data response {rx[-1]:#04x}")
        # Busy: the card holds MISO low. One skip run is capped at 65535 bytes (~49 ms at
        # 10.7 MHz); programming can take up to 250 ms, so keep polling for a second.
        t0 = time.monotonic()
        while True:
            try:
                self.br.spi(count=1, skip=0x00, cs_after=True, div=self.div)
                break
            except BridgeError:
                if time.monotonic() - t0 > 1.0:
                    self.release()
                    raise SdError(f"write lba {lba}: card stayed busy for over 1 s")
        self.release()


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


# ------------------------------------------------------------------ booting the PC
def screen_geometry(br):
    """(start cell, columns, rows) of the text on screen now: 80x25, or 128x48 full-panel."""
    start, ctl = struct.unpack("<H4xH", br.read(VREGS, 8))
    return start & 0x3FFF, *((128, 48) if ctl & 0x8000 else (80, 25))


def print_screen(br, title=""):
    start, cols, rows = screen_geometry(br)
    n = cols * rows * 2
    a = start * 2 & 0x7FFF                      # text memory: 32 KB at B8000, wrapping
    cells = br.read(VRAM + a, min(n, 0x8000 - a))
    if len(cells) < n:
        cells += br.read(VRAM, n - len(cells))
    print(f"---- screen {title}")
    for r in range(rows):
        row = bytes(cells[(r * cols + c) * 2] for c in range(cols))
        print(row.decode("cp437").translate({i: "." for i in range(32)}).rstrip())
    sys.stdout.flush()


LD_REG = BOARD + 0x10           # link-disk server registers (see rtl/soc.v)


def boot(br, a):
    info = br.ping()
    if info["design"] not in (2, 3):
        sys.exit(f"the loaded bitstream is design {info['design']}, not the SoC (2: MCL86, 3: Next186)")
    disk = open(a.disk, "r+b")
    disk_size = os.path.getsize(a.disk)
    if a.baud:
        set_baud(br, Esp(br.ip, os.environ.get("ONECHIP_OTA_PASS")), a.baud)
    if a.cmd == "sdboot":
        ctl = 0x04 | (0x02 if a.cc == 0 else 0)     # overlay on: the boot ROM at FFFF0
        br.write(BOARD + 8, bytes([ctl, a.cc or 6]))
        br.write(BOARD + 8, bytes([ctl | 1, a.cc or 6]))
        if a.reset_only:
            print("8088 reset into the SD boot ROM")
            return
        print("8088 reset into the SD boot ROM. COM1 below; Ctrl-] quits.\n")
        return serve(br, a, disk, disk_size)
    if a.cmd == "serve":
        print(f"serving {a.disk} ({disk_size // 512} sectors) to the running 8088. COM1 below; Ctrl-] quits.\n")
        return serve(br, a, disk, disk_size)
    bios = open(a.bios, "rb").read()
    rom = open(a.rom, "rb").read()
    assert len(bios) == 16384 and rom[:2] == b"\x55\xAA", "build fw/ first (fw/build_bios.sh, nasm)"
    br.write(BOARD + 8, b"\x02")                    # hold the CPU
    print(f"loading BIOS ({len(bios)} bytes) at FC000 and link-disk ROM ({len(rom)}) at C8000")
    br.write(0xFC000, bios)
    br.write(0xC8000, rom)
    for blk in range(0xC0000, 0xF4000, 0x800):     # no stale ROM signatures for the BIOS scan
        if blk != 0xC8000:
            br.write(blk, b"\x00\x00")
    ctl = 0x01 | (0x02 if a.cc == 0 else 0)
    br.write(BOARD + 8, bytes([ctl, a.cc or 6]))
    print(f"8088 running ({'turbo' if a.cc == 0 else f'cc_div {a.cc}'}); serving {a.disk} "
          f"({disk_size // 512} sectors). COM1 below; Ctrl-] quits.\n")
    serve(br, a, disk, disk_size)


class SlipNat:
    """Classic slirp hands port-forwarded connections to ELKS with their real source address,
    127.x for local clients. ELKS's ktcp treats any 127.x address as its own loopback, so
    its replies never leave. This rewrites those sources to 10.0.2.2 (the host, as ELKS sees it)
    on the way in, and back on the way out, per connection, as QEMU's libslirp does."""
    END, ESC, ESC_END, ESC_ESC = 0xC0, 0xDB, 0xDC, 0xDD
    HOST = bytes([10, 0, 2, 2])

    def __init__(self):
        self.conns = {}                         # (proto, client port) -> original 127.x source
        self.buf = {True: bytearray(), False: bytearray()}

    @staticmethod
    def _sum(data):
        if len(data) & 1:
            data += b"\0"
        t = sum(struct.unpack(f"!{len(data) // 2}H", data))
        while t >> 16:
            t = (t & 0xFFFF) + (t >> 16)
        return t

    def _fix(self, p):
        p[10:12] = b"\0\0"
        ihl = (p[0] & 15) * 4
        p[10:12] = struct.pack("!H", ~self._sum(bytes(p[:ihl])) & 0xFFFF)
        proto = p[9]
        if proto in (6, 17) and len(p) >= ihl + 8:
            off = ihl + (16 if proto == 6 else 6)
            if proto == 17 and p[off:off + 2] == b"\0\0":
                return                          # UDP without a checksum
            p[off:off + 2] = b"\0\0"
            seg = bytes(p[ihl:])
            pseudo = bytes(p[12:20]) + struct.pack("!BBH", 0, proto, len(seg))
            c = ~self._sum(pseudo + seg) & 0xFFFF
            p[off:off + 2] = struct.pack("!H", c if c or proto == 6 else 0xFFFF)

    def _rewrite(self, p, inbound):
        if len(p) < 20 or p[0] >> 4 != 4:
            return p
        p = bytearray(p)
        ihl, proto = (p[0] & 15) * 4, p[9]
        ports = p[ihl:ihl + 4] if proto in (6, 17) and len(p) >= ihl + 4 else None
        if inbound and p[12] == 127 and ports:
            self.conns[(proto, bytes(ports[0:2]))] = bytes(p[12:16])
            p[12:16] = self.HOST
            self._fix(p)
        elif not inbound and p[16:20] == self.HOST and ports and (proto, bytes(ports[2:4])) in self.conns:
            p[16:20] = self.conns[(proto, bytes(ports[2:4]))]
            self._fix(p)
        return p

    def feed(self, data, inbound):
        """SLIP bytes in one direction -> SLIP bytes to pass on (whole packets only)."""
        out, b = bytearray(), self.buf[inbound]
        for c in data:
            if c != self.END:
                b.append(c)
                continue
            if b:
                raw = self._unslip(bytes(b))
                pkt = self._rewrite(raw, inbound)
                out += bytes([self.END]) + bytes(pkt).replace(bytes([self.ESC]), bytes([self.ESC, self.ESC_ESC])) \
                    .replace(bytes([self.END]), bytes([self.ESC, self.ESC_END])) + bytes([self.END])
                b.clear()
        return bytes(out)

    def _unslip(self, b):
        out, esc = bytearray(), False
        for c in b:
            if esc:
                out.append({self.ESC_END: self.END, self.ESC_ESC: self.ESC}.get(c, c)); esc = False
            elif c == self.ESC:
                esc = True
            else:
                out.append(c)
        return bytes(out)


def start_slirp(a):
    """slirp (user-space TCP/IP + NAT, no root) on a pty: COM1 carries SLIP to it. ELKS is
    10.0.2.15, the gateway (this host) 10.0.2.2, DNS 10.0.2.3. Host ports forward in."""
    import pty, subprocess, tty
    master, slave = pty.openpty()
    tty.setraw(slave)
    cmd = ["slirp"] + [f"redir {h} {g}" for h, g in a.redir]
    proc = subprocess.Popen(cmd, stdin=slave, stdout=slave, stderr=subprocess.DEVNULL,
                            start_new_session=True)
    os.close(slave)
    fwd = ", ".join(f"port {h} -> ELKS :{g}" for h, g in a.redir) or "nothing"
    print(f"slirp started (pid {proc.pid}): COM1 is SLIP, ELKS is 10.0.2.15. Forwarding {fwd}.")
    if a.redir:
        print("WARNING: slirp's forwarded ports listen on ALL interfaces (it can't bind to localhost):\n"
              "anyone on your network can reach them. Give ELKS's root a password (passwd), or\n"
              "firewall those ports, or run with --redir none.")
    print("Ctrl-] quits.")
    return proc, master


def serve(br, a, disk, disk_size):

    out = sys.stdout.buffer
    slirp = start_slirp(a) if getattr(a, "slirp", False) else None
    nat = SlipNat() if slirp else None
    slog = open(os.environ["OCB_SLIRP_LOG"], "a") if slirp and os.environ.get("OCB_SLIRP_LOG") else None
    def log(tag, data):
        if slog:
            slog.write(f"{time.monotonic():.3f} {tag} {data.hex()}\n"); slog.flush()
    def on_frame(f):
        if f[:1] == b"\x01":
            if slirp:
                log("E>", f[1:])
                d = nat.feed(f[1:], inbound=False)
                if d:
                    os.write(slirp[1], d)
            else:
                out.write(f[1:]); out.flush()
    br.on_frame = on_frame
    pending = bytearray()                       # bytes for COM1, sent as the FIFO has room

    import select, termios, tty
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd) if os.isatty(fd) else None
    if old:
        tty.setraw(fd)
    reqs = 0
    t0 = time.monotonic()
    t_screen = t0 + a.screen_every if a.screen_every else None
    try:
        while not a.seconds or time.monotonic() - t0 < a.seconds:
            if t_screen and time.monotonic() >= t_screen:
                t_screen += a.screen_every
                print_screen(br, f"t={time.monotonic() - t0:.0f}s, {reqs} disk requests, POST {br.read(BOARD + 3, 1)[0]:02x}")
            rr = br.read(BOARD + 6, 22)                 # COM1 free (word 3), link disk (8-13)
            com_free, r = rr[0] | rr[1] << 8, rr[10:22]
            if pending and com_free:
                n = min(com_free, len(pending))
                br.com_send(bytes(pending[:n]))
                log(f"S{n}/{com_free}", bytes(pending[:min(n, 8)]))
                del pending[:n]
            if r[0] & 1:
                cmd, lba = r[1], struct.unpack("<I", r[2:6])[0]
                count, addr = r[6], (r[8] | r[9] << 8 | (r[10] & 0x0F) << 16)
                n = count * 512
                ok = lba * 512 + n <= disk_size
                if ok and cmd == 2:
                    disk.seek(lba * 512)
                    br.write(addr, disk.read(n))
                elif ok and cmd == 3:
                    data = br.read(addr, n)
                    disk.seek(lba * 512); disk.write(data); disk.flush()
                br.write(LD_REG, bytes([0x01 if ok else 0x03]))
                reqs += 1
                continue                                 # requests come in bursts
            if old and select.select([fd], [], [], 0)[0]:
                keys = os.read(fd, 64)
                if b"\x1d" in keys:                   # Ctrl-]
                    break
                if not slirp:
                    pending += keys.replace(b"\n", b"\r")
            if slirp:
                if slirp[0].poll() is not None:
                    print("\r\nslirp exited", end="\r\n")
                    break
                while len(pending) < 4096 and select.select([slirp[1]], [], [], 0)[0]:
                    d = os.read(slirp[1], 4096)
                    log("H>", d)
                    pending += nat.feed(d, inbound=True)
            br.poll(0.002 if pending else 0.01)
    finally:
        if old:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)
        if slirp:
            slirp[0].terminate()
        print(f"\n[{reqs} disk requests served; the 8088 keeps running]")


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
    p = sub.add_parser("keys"); p.add_argument("--seconds", type=float, default=0)
    p = sub.add_parser("cpu"); p.add_argument("action", choices=["stop", "run", "where"])
    here = os.path.dirname(os.path.abspath(__file__))
    p = sub.add_parser("boot")
    p.add_argument("--slirp", action="store_true", help="COM1 is SLIP to slirp: networking for ELKS")
    p.add_argument("--redir", type=lambda v: None if v == "none" else tuple(int(x) for x in v.split(":")), action="append",
                   default=None, metavar="HOST:ELKS", help="forward a host port in (default 2323:23, 2222:22; none: no forwards)")
    p.add_argument("--disk", default=os.path.expanduser(
        "~/.cache/onechip8088/elks/v0.9.2/hd32mbr-minix.img"))
    p.add_argument("--bios", default=os.path.join(here, "../fw/build/bios.bin"))
    p.add_argument("--rom", default=os.path.join(here, "../fw/build/linkdisk.bin"))
    p.add_argument("--baud", type=int, default=0, help="switch the link first (e.g. 2000000)")
    p.add_argument("--cc", type=int, default=0, help="8088-timing divider (0 = turbo)")
    p.add_argument("--seconds", type=float, default=0, help="stop serving after this long")
    p.add_argument("--screen-every", type=float, default=0, help="print the text screen every N s")
    p = sub.add_parser("serve")
    p.add_argument("--slirp", action="store_true", help="COM1 is SLIP to slirp: networking for ELKS")
    p.add_argument("--redir", type=lambda v: None if v == "none" else tuple(int(x) for x in v.split(":")), action="append",
                   default=None, metavar="HOST:ELKS", help="forward a host port in (default 2323:23, 2222:22; none: no forwards)")
    p.add_argument("--disk", default=os.path.expanduser(
        "~/.cache/onechip8088/elks/v0.9.2/hd32mbr-minix.img"))
    p.add_argument("--baud", type=int, default=0)
    p.add_argument("--seconds", type=float, default=0)
    p.add_argument("--screen-every", type=float, default=0)
    sub.add_parser("board")
    p = sub.add_parser("leds"); p.add_argument("value")
    p = sub.add_parser("post"); p.add_argument("value", type=num)
    p = sub.add_parser("sdflash"); p.add_argument("--image")
    p.add_argument("--start", type=num, default=0, help="resume: skip image sectors below this LBA")
    p.add_argument("--base", help="the image last written to the card: write every sector that is "
                                  "non-empty in it or in the new image (undoes what ran since)")
    p.add_argument("--baud", type=int, default=0)
    p = sub.add_parser("sdboot")
    p.add_argument("--slirp", action="store_true", help="COM1 is SLIP to slirp: networking for ELKS")
    p.add_argument("--redir", type=lambda v: None if v == "none" else tuple(int(x) for x in v.split(":")), action="append",
                   default=None, metavar="HOST:ELKS", help="forward a host port in (default 2323:23, 2222:22; none: no forwards)")
    p.add_argument("--reset-only", action="store_true", help="reset into the boot ROM and exit")
    p.add_argument("--disk", default=os.path.expanduser(
        "~/.cache/onechip8088/elks/v0.9.2/hd32mbr-minix.img"), help=argparse.SUPPRESS)
    p.add_argument("--baud", type=int, default=0)
    p.add_argument("--cc", type=int, default=0)
    p.add_argument("--seconds", type=float, default=0)
    p.add_argument("--screen-every", type=float, default=0)
    sub.add_parser("sdinfo")
    p = sub.add_parser("sdread"); p.add_argument("lba", type=num)
    p.add_argument("-n", type=num, default=1); p.add_argument("-o", dest="out")
    p = sub.add_parser("sdtest"); p.add_argument("--lba", type=num); p.add_argument("-n", type=num, default=8)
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
        print_screen(br)
    elif a.cmd == "text":
        raw = a.string.encode("latin-1", "backslashreplace").decode("unicode_escape")
        data = bytearray()
        for ch in raw:
            data += bytes([ord(ch) if ord(ch) < 256 else 0x3F, a.attr])
        start, cols, rows = screen_geometry(br)
        br.write(VRAM + ((start + a.row * cols + a.col) * 2 & 0x7FFF), bytes(data))
    elif a.cmd == "cls":
        start, cols, rows = screen_geometry(br)
        br.write(VRAM, bytes([0x20, a.attr]) * (128 * 48))
    elif a.cmd == "board":
        b = br.read(BOARD, 6)
        mode = {0: "status", 1: "POST code", 2: f"value {b[0]:#04x}"}.get(b[1] & 3, "?")
        dips = " ".join(f"SW{i + 1}={'1' if b[2] >> i & 1 else '0'}" for i in range(8))
        print(f"DIP {b[2]:#04x} ({dips})  POST {b[3]:#04x}  LEDs: {mode}  "
              f"keyboard: {b[4]} waiting, {b[5]} dropped")
    elif a.cmd == "leds":
        if a.value in ("status", "post"):
            br.write(BOARD + 1, bytes([0 if a.value == "status" else 1]))
        else:
            br.write(BOARD, bytes([num(a.value) & 0xFF, 2]))
    elif a.cmd == "post":
        br.write(BOARD + 3, bytes([a.value & 0xFF]))
    elif a.cmd == "keys":
        print("listening for keystrokes" + (f" for {a.seconds:g} s" if a.seconds else " (Ctrl-C stops)"))
        t_end = time.monotonic() + a.seconds if a.seconds else None
        pending = []
        try:
            while t_end is None or time.monotonic() < t_end:
                n = br.read(BOARD + 4, 1)[0]
                if n:
                    pairs = br.read(KB_POP, 2 * n)
                    pending += [pairs[i] for i in range(0, len(pairs), 2) if pairs[i + 1]]
                while pending:                          # decode complete sequences
                    if pending[0] == 0xE1:
                        if len(pending) < 8: break
                        print("  Pause  [e1 14 77 e1 f0 14 f0 77]"); del pending[:8]; continue
                    i, ext, brk = 0, False, False
                    while i < len(pending) and pending[i] in (0xE0, 0xF0):
                        ext |= pending[i] == 0xE0; brk |= pending[i] == 0xF0; i += 1
                    if i == len(pending): break
                    code = pending[i]
                    raw = " ".join(f"{x:02x}" for x in pending[:i + 1])
                    name = (SET2_E0 if ext else SET2).get(code, f"? {code:#04x}")
                    print(f"  {name:<12} {'up  ' if brk else 'down'}  [{raw}]", flush=True)
                    del pending[:i + 1]
                if not n:
                    time.sleep(0.05)
        except KeyboardInterrupt:
            pass
    elif a.cmd == "sdflash":
        sys.path.insert(0, os.path.join(here, "..", "tools"))
        import mksd
        fw = mksd.blob()
        nfw = len(fw) // 512
        if a.baud:
            set_baud(br, Esp(br.ip, os.environ.get("ONECHIP_OTA_PASS")), a.baud)
        br.write(BOARD + 8, b"\x06")                # hold the 8088 (overlay on): the SPI bus is ours
        sd = SdCard(br)

        def put(lba, data):                         # a write, retried after a re-init
            for tries in range(4):
                try:
                    return sd.write(lba, data)
                except (SdError, BridgeError) as e:
                    if tries == 3:
                        raise SdError(f"{e} (after 3 retries)")
                    print(f"  LBA {lba}: {e}; retrying", flush=True)
                    time.sleep(0.2)
                    sd.init()
        try:
            sd.init()
            print(f"card: SD v{sd.version} {'SDHC' if sd.sdhc else 'SDSC'}, {sd.blocks()} sectors")
            t0 = time.monotonic()
            if a.image:
                img = open(a.image, "rb").read()
                if img[510:512] != b"\x55\xAA":
                    sys.exit(f"{a.image}: no MBR signature")
                if a.base:
                    base = open(a.base, "rb").read()
                    base += bytes(max(0, len(img) - len(base)))
                    want = lambda i: any(img[i * 512:(i + 1) * 512]) or any(base[i * 512:(i + 1) * 512])
                    what = f"sectors of {a.image} (non-empty in it or in {a.base})"
                else:
                    want = lambda i: any(img[i * 512:(i + 1) * 512])
                    what = f"non-empty sectors of {a.image}"
                secs = [i for i in range(len(img) // 512)
                        if (i == 0 or i > nfw) and i >= a.start and want(i)]
                print(f"writing {len(secs)} {what}")
                for k, i in enumerate(secs):
                    put(i, img[i * 512:(i + 1) * 512])
                    if k % 500 == 0 and k:
                        el = time.monotonic() - t0
                        print(f"  {k}/{len(secs)}, {el:.0f} s, about {el / k * (len(secs) - k):.0f} s left",
                              flush=True)
                if a.start == 0 and sd.read(0) != img[:512]:
                    sys.exit("verify of the MBR failed")
            print(f"writing the firmware to LBA 1-{nfw}")
            for k in range(nfw):
                put(1 + k, fw[k * 512:(k + 1) * 512])
            bad = [k + 1 for k in range(nfw) if sd.read(1 + k) != fw[k * 512:(k + 1) * 512]]
            if bad:
                sys.exit(f"firmware verify FAILED at LBA {bad[:8]}")
            print(f"firmware verified ({time.monotonic() - t0:.0f} s). The 8088 is held; "
                  f"ocb.py sdboot (or a power cycle) boots from the card.")
        except SdError as e:
            sys.exit(f"SD: {e}")
    elif a.cmd in ("sdinfo", "sdread", "sdtest"):
        sd = SdCard(br)
        try:
            sd.init()
            if a.cmd == "sdinfo":
                n = sd.blocks()
                cid = sd.register(10)
                name = cid[3:8].decode("ascii", "replace")
                print(f"SD v{sd.version} {'SDHC/SDXC (block addressed)' if sd.sdhc else 'SDSC (byte addressed)'}, "
                      f"{n} sectors = {n * 512 / 1e9:.2f} GB; name '{name}', "
                      f"manufacturer {cid[0]:#04x}, OEM '{cid[1:3].decode('ascii', 'replace')}', "
                      f"rev {cid[8] >> 4}.{cid[8] & 15}, serial {struct.unpack('>I', cid[9:13])[0]:#010x}")
            elif a.cmd == "sdread":
                t0 = time.monotonic()
                data = b"".join(sd.read(a.lba + i) for i in range(a.n))
                dt = time.monotonic() - t0
                if a.out:
                    open(a.out, "wb").write(data)
                    print(f"read {a.n} sectors from LBA {a.lba}: {len(data) / dt / 1024:.1f} KiB/s")
                else:
                    hexdump(a.lba * 512, data)
            else:
                lba = a.lba if a.lba is not None else int(sd.blocks() * 0.9)
                orig = [sd.read(lba + i) for i in range(a.n)]
                pats = [bytes((i * 7 + k * 13 + 0x5A) & 0xFF for k in range(512)) for i in range(a.n)]
                t0 = time.monotonic()
                for i in range(a.n):
                    sd.write(lba + i, pats[i])
                t1 = time.monotonic()
                back = [sd.read(lba + i) for i in range(a.n)]
                for i in range(a.n):
                    sd.write(lba + i, orig[i])
                restored = all(sd.read(lba + i) == orig[i] for i in range(a.n))
                ok = back == pats
                print(f"sdtest {a.n} sectors at LBA {lba}: {'OK' if ok else 'MISMATCH'}, "
                      f"originals {'restored' if restored else 'NOT restored'}; "
                      f"write {a.n * 512 / (t1 - t0) / 1024:.1f} KiB/s")
                sys.exit(0 if ok and restored else 1)
        except SdError as e:
            sys.exit(f"SD: {e}")
    elif a.cmd == "cpu":
        if a.action == "where":
            seen = {}
            for _ in range(40):
                cs, ip = struct.unpack("<HH", br.read(BOARD + 28, 4))
                seen[(cs, ip)] = seen.get((cs, ip), 0) + 1
            post = br.read(BOARD + 3, 1)[0]
            print(f"POST {post:02x}; CS:IP samples (prefetch pointer):",
                  ", ".join(f"{c:04x}:{i:04x} x{n}" for (c, i), n in sorted(seen.items())))
        else:
            br.write(BOARD + 8, bytes([0x03 if a.action == "run" else 0x02]))
    elif a.cmd in ("boot", "serve", "sdboot"):
        if a.redir is None:
            a.redir = [(2323, 23), (2222, 22)]
        a.redir = [r for r in a.redir if r]
        boot(br, a)
    elif a.cmd == "baud":
        esp = Esp(br.ip, os.environ.get("ONECHIP_OTA_PASS"))
        ok = set_baud(br, esp, a.rate)
        info = br.ping()
        print(f"link now {br.baud:,.0f} baud (div {info['div']})")
        sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
